"""
Bộ mã hóa video chuẩn H.264 (.mp4) thuần hệ điều hành Windows (100% dùng DLL đã ký Microsoft
trong System32: ole32.dll, mfplat.dll, mfreadwrite.dll qua ctypes).

Không phụ thuộc ffmpeg.exe hay DLL bên thứ ba chưa ký.
Hỗ trợ nhận trực tiếp ảnh `PIL.Image` RGB và xuất MP4 H.264 tương thích mọi trình phát.
"""

from __future__ import annotations

import argparse
import ctypes
from ctypes import POINTER, byref, c_int32, c_int64, c_uint32, c_uint64, c_void_p, c_wchar_p
from pathlib import Path
from typing import Any

from PIL import Image, ImageDraw

# ==============================================================================
# CẤU TRÚC GUID & HẰNG SỐ MICROSOFT MEDIA FOUNDATION (mfapi.h)
# ==============================================================================


class GUID(ctypes.Structure):
    _fields_ = [
        ("Data1", c_uint32),
        ("Data2", ctypes.c_uint16),
        ("Data3", ctypes.c_uint16),
        ("Data4", ctypes.c_uint8 * 8),
    ]

    @classmethod
    def from_str(cls, guid_str: str) -> "GUID":
        s = guid_str.strip("{}").replace("-", "")
        d1 = int(s[0:8], 16)
        d2 = int(s[8:12], 16)
        d3 = int(s[12:16], 16)
        d4 = (ctypes.c_uint8 * 8)(*[int(s[16 + i * 2 : 18 + i * 2], 16) for i in range(8)])
        return cls(d1, d2, d3, d4)


MF_VERSION = 0x00020070
MF_API_VERSION = 0x0070
MFVideoInterlace_Progressive = 2

MF_MT_MAJOR_TYPE = GUID.from_str("48eba18e-f8c9-4687-bf11-0a74c9f96a8f")
MF_MT_SUBTYPE = GUID.from_str("f7e34c9a-42e8-4714-b74b-cb29d72c35e5")
MF_MT_AVG_BITRATE = GUID.from_str("20332624-fb0d-4d9e-bd0d-cbf6786c102e")
MF_MT_INTERLACE_MODE = GUID.from_str("e2724bb8-e676-4806-b4b2-a8d6efb44ccd")
MF_MT_FRAME_SIZE = GUID.from_str("1652c33d-d6b2-4012-b834-72030849a37d")
MF_MT_FRAME_RATE = GUID.from_str("c459a2e8-3d2c-4e44-b132-fee5156c7bb0")
MF_MT_PIXEL_ASPECT_RATIO = GUID.from_str("c6376a1e-8d0a-4027-be45-6d9a0ad39bb6")
MF_MT_ALL_SAMPLES_INDEPENDENT = GUID.from_str("c9173739-5e56-461c-b713-46fb995cb95f")
MF_MT_FIXED_SIZE_SAMPLES = GUID.from_str("b8ebefaf-b718-4e04-b0a9-116769d33394")
MF_MT_SAMPLE_SIZE = GUID.from_str("dad3ab78-1990-408b-bce2-eba673dacc10")
MF_MT_DEFAULT_STRIDE = GUID.from_str("644b4e48-1e02-4516-b0eb-c01ca9d49ac6")
MF_READWRITE_ENABLE_HARDWARE_TRANSFORMS = GUID.from_str("a634a91c-822b-41b9-a494-4de4643612b0")
MF_SINK_WRITER_DISABLE_THROTTLING = GUID.from_str("08b845d8-2b74-4afe-9d53-be16d2d5ae4f")

MFMediaType_Video = GUID.from_str("73646976-0000-0010-8000-00AA00389B71")
MFVideoFormat_H264 = GUID.from_str("34363248-0000-0010-8000-00AA00389B71")
MFVideoFormat_RGB32 = GUID.from_str("00000016-0000-0010-8000-00AA00389B71")
MFVideoFormat_ARGB32 = GUID.from_str("00000015-0000-0010-8000-00AA00389B71")
MFVideoFormat_RGB24 = GUID.from_str("00000014-0000-0010-8000-00AA00389B71")

_ole32 = ctypes.windll.ole32
_mfplat = ctypes.windll.mfplat
_mfreadwrite = ctypes.windll.mfreadwrite

_ole32.CoInitializeEx.argtypes = [c_void_p, c_uint32]
_ole32.CoInitializeEx.restype = c_int32

_mfplat.MFStartup.argtypes = [c_uint32, c_uint32]
_mfplat.MFStartup.restype = c_int32
_mfplat.MFShutdown.argtypes = []
_mfplat.MFShutdown.restype = c_int32
_mfplat.MFCreateAttributes.argtypes = [POINTER(c_void_p), c_uint32]
_mfplat.MFCreateAttributes.restype = c_int32
_mfplat.MFCreateMediaType.argtypes = [POINTER(c_void_p)]
_mfplat.MFCreateMediaType.restype = c_int32
_mfplat.MFCreateSample.argtypes = [POINTER(c_void_p)]
_mfplat.MFCreateSample.restype = c_int32
_mfplat.MFCreateMemoryBuffer.argtypes = [c_uint32, POINTER(c_void_p)]
_mfplat.MFCreateMemoryBuffer.restype = c_int32

_mfreadwrite.MFCreateSinkWriterFromURL.argtypes = [
    c_wchar_p,
    c_void_p,
    c_void_p,
    POINTER(c_void_p),
]
_mfreadwrite.MFCreateSinkWriterFromURL.restype = c_int32


def _check_hr(hr: int, label: str) -> None:
    if hr < 0:
        raise OSError(f"Media Foundation error [{label}]: HRESULT=0x{hr & 0xFFFFFFFF:08X}")


def _vcall(ptr: c_void_p, slot: int, restype: Any, argtypes: list[Any], *args: Any) -> Any:
    vtbl = ctypes.cast(ptr, POINTER(POINTER(c_void_p))).contents
    fn_type = ctypes.WINFUNCTYPE(restype, c_void_p, *argtypes)
    fn = ctypes.cast(vtbl[slot], fn_type)
    return fn(ptr, *args)


def _release(ptr: c_void_p | None) -> None:
    if ptr and getattr(ptr, "value", None):
        _vcall(ptr, 2, c_uint32, [])


def _pack_u64(hi: int, lo: int) -> int:
    return ((hi & 0xFFFFFFFF) << 32) | (lo & 0xFFFFFFFF)


class MFVideoWriter:
    """Ghi luồng ảnh PIL Image (RGB) thành file MP4 H.264 bằng Windows Media Foundation."""

    def __init__(
        self,
        out_path: str | Path,
        width: int = 1280,
        height: int = 720,
        fps: int = 24,
        bitrate: int = 6_000_000,
    ) -> None:
        self.out_path = Path(out_path)
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self.frame_duration = 10_000_000 // self.fps  # đơn vị 100-nanosecond
        self.frame_idx = 0
        self._closed = False

        self._mf_started = False
        self._sink = c_void_p()
        self._stream_idx = c_uint32(0)

        hr = _ole32.CoInitializeEx(None, 0)
        # 0x80010106 = RPC_E_CHANGED_MODE (đã init STA bởi pywin32 -> bình thường)
        if hr < 0 and (hr & 0xFFFFFFFF) != 0x80010106:
            _check_hr(hr, "CoInitializeEx")

        _check_hr(_mfplat.MFStartup(MF_VERSION, 0), "MFStartup")
        self._mf_started = True

        out_type = c_void_p()
        in_type = c_void_p()
        sw_attrs = c_void_p()
        try:
            _check_hr(_mfplat.MFCreateAttributes(byref(sw_attrs), c_uint32(2)), "MFCreateAttributes")
            _check_hr(_vcall(sw_attrs, 21, c_int32, [POINTER(GUID), c_uint32], byref(MF_READWRITE_ENABLE_HARDWARE_TRANSFORMS), c_uint32(1)), "sw.HW")
            _check_hr(_vcall(sw_attrs, 21, c_int32, [POINTER(GUID), c_uint32], byref(MF_SINK_WRITER_DISABLE_THROTTLING), c_uint32(1)), "sw.THROTTLE")

            _check_hr(
                _mfreadwrite.MFCreateSinkWriterFromURL(
                    str(self.out_path.resolve()), None, sw_attrs, byref(self._sink)
                ),
                "MFCreateSinkWriterFromURL",
            )

            # 1) Cấu hình luồng đầu ra H.264
            _check_hr(_mfplat.MFCreateMediaType(byref(out_type)), "MFCreateMediaType(out)")
            _check_hr(_vcall(out_type, 24, c_int32, [POINTER(GUID), POINTER(GUID)], byref(MF_MT_MAJOR_TYPE), byref(MFMediaType_Video)), "out.MAJOR")
            _check_hr(_vcall(out_type, 24, c_int32, [POINTER(GUID), POINTER(GUID)], byref(MF_MT_SUBTYPE), byref(MFVideoFormat_H264)), "out.SUBTYPE")
            _check_hr(_vcall(out_type, 21, c_int32, [POINTER(GUID), c_uint32], byref(MF_MT_AVG_BITRATE), c_uint32(bitrate)), "out.BITRATE")
            _check_hr(_vcall(out_type, 21, c_int32, [POINTER(GUID), c_uint32], byref(MF_MT_INTERLACE_MODE), c_uint32(MFVideoInterlace_Progressive)), "out.INTERLACE")
            _check_hr(_vcall(out_type, 22, c_int32, [POINTER(GUID), c_uint64], byref(MF_MT_FRAME_SIZE), c_uint64(_pack_u64(self.width, self.height))), "out.SIZE")
            _check_hr(_vcall(out_type, 22, c_int32, [POINTER(GUID), c_uint64], byref(MF_MT_FRAME_RATE), c_uint64(_pack_u64(self.fps, 1))), "out.FPS")
            _check_hr(_vcall(out_type, 22, c_int32, [POINTER(GUID), c_uint64], byref(MF_MT_PIXEL_ASPECT_RATIO), c_uint64(_pack_u64(1, 1))), "out.PAR")

            _check_hr(_vcall(self._sink, 3, c_int32, [c_void_p, POINTER(c_uint32)], out_type, byref(self._stream_idx)), "AddStream")

            # 2) Cấu hình luồng đầu vào RGB32 (thử RGB32 trước, dự phòng ARGB32)
            _check_hr(_mfplat.MFCreateMediaType(byref(in_type)), "MFCreateMediaType(in)")
            _check_hr(_vcall(in_type, 24, c_int32, [POINTER(GUID), POINTER(GUID)], byref(MF_MT_MAJOR_TYPE), byref(MFMediaType_Video)), "in.MAJOR")
            _check_hr(_vcall(in_type, 24, c_int32, [POINTER(GUID), POINTER(GUID)], byref(MF_MT_SUBTYPE), byref(MFVideoFormat_RGB32)), "in.SUBTYPE")
            _check_hr(_vcall(in_type, 21, c_int32, [POINTER(GUID), c_uint32], byref(MF_MT_INTERLACE_MODE), c_uint32(MFVideoInterlace_Progressive)), "in.INTERLACE")
            _check_hr(_vcall(in_type, 22, c_int32, [POINTER(GUID), c_uint64], byref(MF_MT_FRAME_SIZE), c_uint64(_pack_u64(self.width, self.height))), "in.SIZE")
            _check_hr(_vcall(in_type, 22, c_int32, [POINTER(GUID), c_uint64], byref(MF_MT_FRAME_RATE), c_uint64(_pack_u64(self.fps, 1))), "in.FPS")
            _check_hr(_vcall(in_type, 22, c_int32, [POINTER(GUID), c_uint64], byref(MF_MT_PIXEL_ASPECT_RATIO), c_uint64(_pack_u64(1, 1))), "in.PAR")
            _check_hr(_vcall(in_type, 21, c_int32, [POINTER(GUID), c_uint32], byref(MF_MT_ALL_SAMPLES_INDEPENDENT), c_uint32(1)), "in.INDEP")
            _check_hr(_vcall(in_type, 21, c_int32, [POINTER(GUID), c_uint32], byref(MF_MT_FIXED_SIZE_SAMPLES), c_uint32(1)), "in.FIXED")
            _check_hr(_vcall(in_type, 21, c_int32, [POINTER(GUID), c_uint32], byref(MF_MT_SAMPLE_SIZE), c_uint32(self.width * self.height * 4)), "in.SAMPLESIZE")
            _check_hr(_vcall(in_type, 21, c_int32, [POINTER(GUID), c_uint32], byref(MF_MT_DEFAULT_STRIDE), c_uint32(self.width * 4)), "in.STRIDE")

            hr_in = _vcall(self._sink, 4, c_int32, [c_uint32, c_void_p, c_void_p], self._stream_idx, in_type, None)
            if hr_in < 0:
                _check_hr(_vcall(in_type, 24, c_int32, [POINTER(GUID), POINTER(GUID)], byref(MF_MT_SUBTYPE), byref(MFVideoFormat_ARGB32)), "in.ARGB32")
                _check_hr(_vcall(self._sink, 4, c_int32, [c_uint32, c_void_p, c_void_p], self._stream_idx, in_type, None), "SetInputMediaType")
            _check_hr(_vcall(self._sink, 5, c_int32, []), "BeginWriting")
        finally:
            _release(sw_attrs)
            _release(out_type)
            _release(in_type)

    def write_pil_image(self, img: Image.Image) -> None:
        if self._closed:
            raise RuntimeError("MFVideoWriter đã đóng.")
        if img.size != (self.width, self.height):
            img = img.resize((self.width, self.height), Image.Resampling.BILINEAR)
        # Vì đã đặt MF_MT_DEFAULT_STRIDE = +width * 4 (top-down), không cần lật dọc
        raw = img.convert("RGBA").tobytes("raw", "BGRA")
        cb_len = self.width * self.height * 4

        sample = c_void_p()
        buf = c_void_p()
        try:
            _check_hr(_mfplat.MFCreateMemoryBuffer(c_uint32(cb_len), byref(buf)), "MFCreateMemoryBuffer")
            ptr_data = c_void_p()
            _check_hr(_vcall(buf, 3, c_int32, [POINTER(c_void_p), c_void_p, c_void_p], byref(ptr_data), None, None), "Buffer.Lock")
            ctypes.memmove(ptr_data.value, raw, cb_len)
            _check_hr(_vcall(buf, 4, c_int32, []), "Buffer.Unlock")
            _check_hr(_vcall(buf, 6, c_int32, [c_uint32], c_uint32(cb_len)), "Buffer.SetCurrentLength")

            _check_hr(_mfplat.MFCreateSample(byref(sample)), "MFCreateSample")
            _check_hr(_vcall(sample, 42, c_int32, [c_void_p], buf), "Sample.AddBuffer")
            rt_start = self.frame_idx * self.frame_duration
            _check_hr(_vcall(sample, 36, c_int32, [c_int64], c_int64(rt_start)), "Sample.SetSampleTime")
            _check_hr(_vcall(sample, 38, c_int32, [c_int64], c_int64(self.frame_duration)), "Sample.SetSampleDuration")

            _check_hr(_vcall(self._sink, 6, c_int32, [c_uint32, c_void_p], self._stream_idx, sample), "WriteSample")
            self.frame_idx += 1
        finally:
            _release(sample)
            _release(buf)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            if getattr(self._sink, "value", None):
                _check_hr(_vcall(self._sink, 11, c_int32, []), "Finalize")
        finally:
            _release(self._sink)
            self._sink = c_void_p()
            if self._mf_started:
                _mfplat.MFShutdown()
                self._mf_started = False

    def __enter__(self) -> "MFVideoWriter":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()


def _self_test() -> int:
    test_path = Path(__file__).resolve().parents[1] / "temp" / "mf_test.mp4"
    print(f"=== SELF-TEST MEDIA FOUNDATION H.264 -> {test_path} ===")
    with MFVideoWriter(test_path, width=640, height=360, fps=24, bitrate=2_000_000) as vw:
        for i in range(24):
            img = Image.new("RGB", (640, 360), (20 + i * 6, 40, 90))
            d = ImageDraw.Draw(img)
            d.rectangle([40 + i * 16, 120, 140 + i * 16, 220], fill=(255, 140, 20))
            vw.write_pil_image(img)

    data = test_path.read_bytes()
    has_ftyp = b"ftyp" in data[:64]
    print(f"  Size = {len(data)} bytes | MP4 header ftyp = {has_ftyp}")
    if len(data) < 4096 or not has_ftyp:
        raise RuntimeError("Self-test MP4 không hợp lệ!")
    test_path.unlink(missing_ok=True)
    print("  Self-test PASS (đã dọn file tạm).")
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        raise SystemExit(_self_test())
