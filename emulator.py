#!/usr/bin/env python3
"""Xiaomi Watch S1 (1.4.174) 獨立互動模擬器。

直接執行即可啟動本機網頁控制介面，不需任何命令列參數：
    python3 emulator.py
"""
from __future__ import annotations

import collections
import ctypes
import ctypes.util
import datetime
import fcntl
import hashlib
import hmac
import json
import os
import pty
import re
import secrets
import select
import shutil
import signal
import socket
import struct
import subprocess
import sys
import termios
import threading
import time
import warnings
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parent
FIRMWARE_DIR = ROOT / 'firmware'
WEB_DIR = ROOT / 'web'
RUNTIME_DIR = ROOT / 'runtime'
BASE_DIR = RUNTIME_DIR / 'base'
SESSION_DIR = RUNTIME_DIR / 'session'
LOCK_FILE = SESSION_DIR / '.emulator.lock'

# ---- 原廠 1.4.174 OTA 與快閃記憶體常數 ----
DEFAULT_OTA_NAME = 'Xiaomi-Watch-S1-Global-1.4.174-OTA.bin'
FLASH_BASE = 0x08000000
FLASH_SIZE = 0x400000
PARAMS_MAIN = 0x0805C000
PARAMS_BACKUP = 0x0805E000
PARAMS_SIZE = 0x600
STATE_RECORD = 0x083FE000

BL_OTA_OFFSET = 0x052B4263
BL_SIZE = 0x3C6F0
BL_SHA256 = '7e77cdb6cf4f78abe75889a14c483714ac3942cf66e629a46c742ec9f2e90ac0'

APP_SLOT = 0x08060000
APP_IMAGE_OFFSET = 0x2000
APP_HDR_OTA_OFFSET = 0x9B7
HDR_SIZE = 0x140
APP_SIZE = 0x377546
APP_SHA256 = '3049164de17bf487cf8d94a3ef58b70e8f64f31a2450660a3613f39fd82b3d66'

OTA_EMMC_SIZE = 1024 * 1024 * 1024  # 1 GiB FAT32 容納原廠完整資源
OTA_PATHS = {
    0: '/ota/p_st_boot.bin',
    1: '/ota/p_st_firm.bin',
    4: '/ota/p_ui_patch.bin',
    5: '/ota/p_guifont.bin',
    6: '/ota/p_watch_face.bin',
    7: '/ota/p_gps_firm.bin',
    8: '/ota/p_animation_img.bin',
    9: '/ota/p_fonttab.bin',
    10: '/ota/p_bes_boot.bin',
    11: '/ota/p_bes_firm.bin',
    12: '/ota/p_wifi_rtos_firm.bin',
    13: '/ota/p_wifi_slib_firm.bin',
}
WIFI_RESOURCES = (
    '/NAND/bcm_wifi_fw_user.bin',
    '/NAND/bcm_wifi_fw_factory.bin',
    '/NAND/bcm_wifi_nvram.bin',
    '/NAND/bcm_wifi_clm.bin',
)
GNSS_RESOURCE = '/NAND/GPS_FIRM.BIN'

# ---- 執行期常數 ----
PANEL_SIZE = 466
RTC_SYNC_AT = 10.0          # Application 在約 10 模擬秒前完成 RTC 初始化
MIN_HOLD_SEC = 0.25         # 模擬較實機慢，保證最短按住時間以免韌體去抖動略過
FRAME_POLL_SEC = 0.25
DEFAULT_PORT = 8000
MAX_PORT_TRIES = 20

BUTTON_PINS = {
    'k1': 'gpioPortE Drive 6',
    'k2': 'gpioPortA Drive 3',
}

SIMTIME_CMD = (
    'python "emit(\'SIMTIME\', str(emulationManager.CurrentEmulation'
    '.MasterTimeSource.ElapsedVirtualTime.TotalSeconds))"'
)
ANSI_RE = re.compile(r'\x1b(\[[0-9;?]*[A-Za-z]|[=>])')
POLL_PREFIXES = (
    'python "emit(',
    'dsi DumpPanel',
    'Renode',
    'Including script',
)
ERROR_MARKERS = (
    '[ERROR]',
    'There was an error executing command',
    'Errors during compilation',
    'Could not compile',
    'error CS',
    'No such command or device',
    'Parameters did not match',
    'Could not find',
    'Unhandled exception',
    'Exception:',
)


# ---- 工具函式 ----

def crc_s1(data: bytes, crc: int = 0) -> int:
    """手錶 OTA 容器與參數區使用的 CRC-32（反射多項式 0xEDB88320，init=0, xorout=0）。"""
    return ~zlib.crc32(data, ~crc & 0xFFFFFFFF) & 0xFFFFFFFF


def _fatfs():
    try:
        warnings.filterwarnings('ignore')
        from pyfatfs.PyFat import PyFat
        from pyfatfs.PyFatFS import PyFatFS
        return PyFat, PyFatFS
    except ImportError as exc:
        raise SystemExit(
            '缺少相依套件 pyfatfs，請先執行：pip install -r requirements.txt'
        ) from exc


def find_renode() -> Path:
    candidates: list[Path] = []
    env_bin = os.environ.get('RENODE_BIN')
    if env_bin:
        candidates.append(Path(env_bin))
    which_bin = shutil.which('renode')
    if which_bin:
        candidates.append(Path(which_bin))
    candidates.extend([
        Path('/Applications/Renode.app/Contents/MacOS/renode'),
        Path('/opt/renode/renode'),
        Path('/usr/bin/renode'),
        Path('/usr/local/bin/renode'),
    ])
    for path in candidates:
        if path.is_file() and os.access(path, os.X_OK):
            return path
    raise SystemExit(
        '找不到 Renode 執行檔。請先安裝 Renode，或透過 RENODE_BIN 環境變數指定路徑。'
    )


def find_ota_file() -> Path:
    preferred = FIRMWARE_DIR / DEFAULT_OTA_NAME
    if preferred.is_file():
        return preferred
    bins = sorted(FIRMWARE_DIR.glob('*.bin'))
    if bins:
        return bins[0]
    raise SystemExit(
        f'在 {FIRMWARE_DIR} 找不到原廠 OTA 檔（{DEFAULT_OTA_NAME}）。'
    )


def pid_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def clone_or_sparse_copy(src: Path, dst: Path) -> str:
    """複製大型映像但不填滿空洞；macOS APFS 使用 clonefile 幾乎零耗時與空間。"""
    dst.unlink(missing_ok=True)
    if sys.platform == 'darwin':
        libc_name = ctypes.util.find_library('c')
        if libc_name:
            libc = ctypes.CDLL(libc_name, use_errno=True)
            libc.clonefile.argtypes = (ctypes.c_char_p, ctypes.c_char_p, ctypes.c_uint32)
            if libc.clonefile(os.fsencode(src), os.fsencode(dst), 0) == 0:
                return 'clone'
            dst.unlink(missing_ok=True)
    chunk_size = 1 << 20
    zero = bytes(chunk_size)
    with open(src, 'rb') as fi, open(dst, 'wb') as fo:
        while block := fi.read(chunk_size):
            if block == zero[:len(block)]:
                fo.seek(len(block), os.SEEK_CUR)
            else:
                fo.write(block)
        fo.truncate(fo.tell())
    return 'sparse'


def read_ppm_rgb(ppm_path: Path) -> tuple[int, int, bytes]:
    with ppm_path.open('rb') as ppm:
        if ppm.readline().strip() != b'P6':
            raise ValueError('expected P6 PPM')
        width, height = map(int, ppm.readline().split())
        if width <= 0 or height <= 0 or ppm.readline().strip() != b'255':
            raise ValueError('invalid PPM dimensions or depth')
        rgb = ppm.read()
    if len(rgb) != width * height * 3:
        raise ValueError('truncated PPM payload')
    return width, height, rgb


def rgb_to_png(width: int, height: int, rgb: bytes) -> bytes:
    stride = width * 3

    def chunk(kind: bytes, data: bytes) -> bytes:
        payload = kind + data
        return struct.pack('>I', len(data)) + payload + struct.pack('>I', zlib.crc32(payload))

    header = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
    scanlines = b''.join(b'\0' + rgb[i:i + stride] for i in range(0, len(rgb), stride))
    return (
        b'\x89PNG\r\n\x1a\n'
        + chunk(b'IHDR', header)
        + chunk(b'IDAT', zlib.compress(scanlines, level=3))
        + chunk(b'IEND', b'')
    )


def encode_notify_push(
    app_id: str,
    app_name: str,
    title: str,
    text: str,
    date: str,
    uid: int,
) -> tuple[int, bytes]:
    """編碼 BES DC 0x028C（手機推播通知）payload 與 param bitmask。"""
    fields = [app_id, app_name, title, '', text, date]
    mask = 0
    hdr = bytearray(44)
    tail = bytearray()
    for i, val in enumerate(fields):
        if val:
            mask |= 1 << i
            struct.pack_into('<I', hdr, i * 4, 1)
            tail.extend(val.encode('utf-8') + b'\x00')
        else:
            tail.append(0)
    struct.pack_into('<I', hdr, 0x18, uid)
    return mask, bytes(hdr) + bytes(tail)


def encode_bes_time_sync(dt: datetime.datetime) -> bytes:
    """編碼 BES DC 0x007A（12-byte 時間同步訊息：UTC timestamp + 15 分鐘為單位的時區偏移）。"""
    local_dt = dt.astimezone()
    utc_ts = int(local_dt.timestamp())
    offset = local_dt.utcoffset()
    tz_quarters = int(round(offset.total_seconds() / 900)) if offset else 0
    tz_quarters = max(-48, min(56, tz_quarters))
    return struct.pack('<IIbBBB', 0, utc_ts, tz_quarters, 0, 0, 0)


def soc_to_millivolts(soc: int) -> int:
    """依鋰電池常見放電曲線將電量百分比映射至近似電壓（mV）。"""
    soc = max(0, min(100, int(soc)))
    if soc <= 5:
        return 3300 + soc * 40
    if soc <= 20:
        return 3500 + (soc - 5) * 14
    if soc <= 90:
        return 3710 + int((soc - 20) * 8.2)
    return 4284 + int((soc - 90) * 11.6)


# ---- 原廠 OTA 解析與 Base 映像建置 ----

def read_ota_container(ota_path: Path) -> tuple[bytes, dict[int, tuple[int, int, int, int, int]]]:
    with open(ota_path, 'rb') as f:
        head = f.read(0x35)
        count = head[0x34]
        records = f.read(count * 0x10E)
        version = head[0x0C:0x10]
        comps: dict[int, tuple[int, int, int, int, int]] = {}
        offset = 0x35 + count * 0x10E + 4
        for i in range(count):
            rec = records[i * 0x10E:(i + 1) * 0x10E]
            cid = rec[0]
            method = rec[1]
            tag = struct.unpack('<I', rec[0x02:0x06])[0]
            size = struct.unpack('>I', rec[0x06:0x0A])[0]
            crc = struct.unpack('>I', rec[0x10A:0x10E])[0]
            comps[cid] = (method, tag, offset, size, crc)
            offset += size
    return version, comps


def extract_stock_flash_and_ota(ota_path: Path, flash_dst: Path, emmc_dst: Path) -> None:
    """從原廠 OTA 抽出 bootloader、Application slot 與所有待安裝元件，準備初次 bootloader OTA 解包。"""
    PyFat, PyFatFS = _fatfs()

    with open(ota_path, 'rb') as f:
        f.seek(BL_OTA_OFFSET)
        bootloader = f.read(BL_SIZE)
        if hashlib.sha256(bootloader).hexdigest() != BL_SHA256:
            raise ValueError('OTA 內 bootloader SHA-256 驗證失敗')

        f.seek(APP_HDR_OTA_OFFSET)
        slot_blob = f.read(APP_IMAGE_OFFSET + APP_SIZE)
        if slot_blob[:4] != b'SFU1':
            raise ValueError('OTA 內 Application SFU1 標頭遺失')
        if hashlib.sha256(slot_blob[APP_IMAGE_OFFSET:]).hexdigest() != APP_SHA256:
            raise ValueError('OTA 內 Application SHA-256 驗證失敗')

    version, comps = read_ota_container(ota_path)
    version_word = int.from_bytes(version, 'big')

    params = bytearray(PARAMS_SIZE)
    struct.pack_into('<II', params, 0x04, version_word, version_word)
    struct.pack_into('<II', params, 0x0C, 0, 1)  # fail_count=0, upgrade flag=1

    ota_files: dict[str, bytes] = {}
    with open(ota_path, 'rb') as f:
        for cid, (method, tag, offset, size, crc) in comps.items():
            f.seek(offset)
            data = f.read(size)
            if crc_s1(data) != crc:
                raise ValueError(f'OTA 元件 {cid} CRC 驗證失敗')
            struct.pack_into('<4I', params, 0x3FC + cid * 0x10, tag, size, crc, method)
            struct.pack_into('<4I', params, 0x1FC + cid * 0x10, (tag - 1) & 0xFFFFFFFF, 0, 0, 0)
            if cid in OTA_PATHS:
                ota_files[OTA_PATHS[cid]] = data
    struct.pack_into('<I', params, 0x5FC, crc_s1(bytes(params[:0x5FC])))

    flash = bytearray(b'\xff' * FLASH_SIZE)
    flash[0:len(bootloader)] = bootloader
    slot_off = APP_SLOT - FLASH_BASE
    flash[slot_off:slot_off + len(slot_blob)] = slot_blob
    flash[PARAMS_MAIN - FLASH_BASE:PARAMS_MAIN - FLASH_BASE + PARAMS_SIZE] = params
    flash[PARAMS_BACKUP - FLASH_BASE:PARAMS_BACKUP - FLASH_BASE + PARAMS_SIZE] = params
    state_off = STATE_RECORD - FLASH_BASE
    flash[state_off:state_off + 4] = struct.pack('<i', 1)  # BootMode = 1
    flash_dst.write_bytes(flash)

    with open(emmc_dst, 'wb') as f:
        f.truncate(OTA_EMMC_SIZE)
    pf = PyFat()
    pf.mkfs(str(emmc_dst), PyFat.FAT_TYPE_FAT32, size=OTA_EMMC_SIZE, label='NAND')
    pf.close()
    with PyFatFS(str(emmc_dst)) as fs:
        for path, data in ota_files.items():
            parent = os.path.dirname(path)
            if parent and parent != '/':
                fs.makedirs(parent, recreate=True)
            fs.writebytes(path, data)


# ---- 核心模擬器 ----

class WatchEmulator:
    def __init__(self, renode_bin: Path, ota_path: Path):
        self.renode_bin = renode_bin
        self.ota_path = ota_path

        self.cmd_lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.lifecycle_lock = threading.Lock()

        self.fw_logs: collections.deque[dict] = collections.deque(maxlen=400)
        self.ctrl_logs: collections.deque[dict] = collections.deque(maxlen=400)
        self.log_seq = 0
        self.log_rev = 0

        self.phase = 'init'          # init | provisioning | booting | running | fault | stopped
        self.status_text = '初始化中'
        self.error: str | None = None

        self.frame_png = b''
        self.frame_hash = b''
        self.frame_id = 0
        self.frame_pending = False

        self.sim_time = 0.0
        self.sim_samples: collections.deque[tuple[float, float]] = collections.deque(maxlen=20)
        self.wall_anchor = time.monotonic()
        self.sim_anchor = 0.0

        self.user_paused = False
        self.pace_paused = False
        self.realtime = True
        self.rtc_synced = False
        self.app_ready = False

        # 硬體互動狀態（皆對應真實周邊模型）
        self.charging = False
        self.charge_phase = 3        # 1..5 (3=CC)
        self.battery_soc = 85
        self.gnss_available = False
        self.gnss_nmea = True
        self.wifi_available = False
        self.notify_wake = True
        self.notify_uid = 100
        self.vibration_seq = 0
        self.last_vibration = ''

        # 開機前寫入 eMMC 的顯示偏好（可在 UI 調整後重啟套用）
        self.screen_seconds = 30
        self.aod = False

        self.held_at: dict[str, float] = {}
        self.release_timers: dict[str, threading.Timer] = {}
        self.pending_echo: collections.deque[str] = collections.deque(maxlen=128)

        self.proc: subprocess.Popen | None = None
        self.master_fd: int | None = None
        self.stop_event = threading.Event()
        self.session_gen = 0

    # ---- 日誌與狀態 ----

    def add_log(self, kind: str, text: str) -> None:
        text = text.strip()
        if not text:
            return
        now_str = datetime.datetime.now().strftime('%H:%M:%S')
        with self.state_lock:
            self.log_rev += 1
            buf = self.fw_logs if kind == 'fw' else self.ctrl_logs
            if buf and buf[-1]['kind'] == kind and buf[-1]['text'] == text:
                buf[-1]['count'] += 1
                buf[-1]['ts'] = now_str
                return
            self.log_seq += 1
            buf.append({
                'id': self.log_seq,
                'ts': now_str,
                'kind': kind,
                'text': text,
                'count': 1,
            })

    def clear_logs(self) -> None:
        with self.state_lock:
            self.fw_logs.clear()
            self.ctrl_logs.clear()
            self.log_rev += 1

    def set_status(self, phase: str, text: str, error: str | None = None) -> None:
        with self.state_lock:
            self.phase = phase
            self.status_text = text
            if error is not None:
                self.error = error

    # ---- 啟動與重開機生命週期 ----

    def start_background(self) -> None:
        threading.Thread(target=self._bootstrap_and_boot, daemon=True, name='emu-boot').start()

    def _acquire_lock(self) -> None:
        SESSION_DIR.mkdir(parents=True, exist_ok=True)
        if LOCK_FILE.exists():
            pids = [int(p) for p in LOCK_FILE.read_text().split() if p.isdigit()]
            if pids and pids[0] != os.getpid() and pid_alive(pids[0]):
                raise RuntimeError(f'另一個 Watch S1 模擬器正在執行（PID {pids[0]}）')
            for pid in pids[1:]:
                if pid_alive(pid):
                    try:
                        os.kill(pid, signal.SIGKILL)
                    except OSError:
                        pass
        LOCK_FILE.write_text(str(os.getpid()))

    def _update_lock(self, child_pid: int | None) -> None:
        SESSION_DIR.mkdir(parents=True, exist_ok=True)
        content = f'{os.getpid()} {child_pid}' if child_pid else str(os.getpid())
        LOCK_FILE.write_text(content)

    def _base_ready(self) -> bool:
        flash = BASE_DIR / 'flash.bin'
        state = BASE_DIR / 'flash.state'
        emmc = BASE_DIR / 'emmc.img'
        return (
            flash.is_file() and flash.stat().st_size == FLASH_SIZE
            and state.is_file() and state.stat().st_size > 0
            and emmc.is_file() and emmc.stat().st_size > 0
        )

    def _provision_base(self) -> None:
        """初次啟動：用原廠 bootloader 透過 Renode 完整解包 OTA 資源到 runtime/base/。"""
        self.set_status('provisioning', '初次解包原廠 OTA 資源中（僅執行一次，約需數分鐘）')
        self.add_log('sys', f'偵測到尚未建立基礎映像，開始從 {self.ota_path.name} 解包原廠資源…')

        tmp_dir = RUNTIME_DIR / 'provision'
        shutil.rmtree(tmp_dir, ignore_errors=True)
        tmp_dir.mkdir(parents=True, exist_ok=True)

        flash_in = tmp_dir / 'flash_in.bin'
        emmc_img = tmp_dir / 'emmc.img'
        flash_out = tmp_dir / 'flash_after.bin'
        state_out = tmp_dir / 'flash_after.state'

        self.add_log('sys', '正在驗證原廠 OTA SHA-256 並建立 1 GiB FAT32 映像…')
        extract_stock_flash_and_ota(self.ota_path, flash_in, emmc_img)

        rel = lambda p: os.path.relpath(p, ROOT)  # noqa: E731
        resc = tmp_dir / 'provision.resc'
        resc.write_text('\n'.join([
            f'$flash_image = @{rel(flash_in)}',
            f'$emmc_image = @{rel(emmc_img)}',
            '$log_level = 3',
            'include @platform/watch_s1.resc',
            'emulation RunFor "200"',
            'flash_ctrl EndPowerSession',
            f'flash_ctrl SaveImage "{flash_out.resolve()}"',
            f'flash_ctrl SaveState "{state_out.resolve()}"',
            'quit',
        ]) + '\n')

        self.add_log('sys', '已啟動 Renode 執行 bootloader OTA 安裝程序…')
        master, slave = pty.openpty()
        stdin_r, stdin_w = os.pipe()
        proc = subprocess.Popen(
            [str(self.renode_bin), '--disable-xwt', '--console', '--plain', '-e', f'include @{rel(resc)}'],
            cwd=ROOT,
            stdin=stdin_r,
            stdout=slave,
            stderr=slave,
            close_fds=True,
        )
        os.close(slave)
        os.close(stdin_r)
        self._update_lock(proc.pid)

        handoff_seen = False
        pending = ''
        log_path = tmp_dir / 'provision.log'
        try:
            with open(log_path, 'w', buffering=1) as logf:
                while not self.stop_event.is_set():
                    ready, _, _ = select.select([master], [], [], 1.0)
                    if not ready:
                        if proc.poll() is not None:
                            break
                        continue
                    try:
                        chunk = os.read(master, 65536).decode('utf-8', 'replace')
                    except OSError:
                        break
                    if not chunk:
                        break
                    pending += chunk.replace('\r\n', '\n')
                    *lines, pending = pending.split('\n')
                    for line in lines:
                        logf.write(line + '\n')
                        clean = ANSI_RE.sub('', line).replace('\r', '')
                        m = re.search(r'@@EV (\w+) ?(.*)$', clean)
                        if not m:
                            continue
                        kind, text = m.groups()
                        if kind == 'HANDOFF':
                            handoff_seen = True
                            self.add_log('event', f'OTA 解包完成並通過驗簽交接 ({text})')
                        elif kind == 'LOG':
                            if 'Percent' in text:
                                self.set_status('provisioning', f'初次解包原廠 OTA：{text}')
                            elif not text.startswith(('platform_flash_', 'sum[', 'REC HEX', 'seek file')):
                                self.add_log('fw', text)
                        elif kind in ('FAULT', 'HALT'):
                            raise RuntimeError(f'OTA 解包異常：{text}')
            proc.wait(timeout=15)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            os.close(master)
            os.close(stdin_w)
            self._update_lock(None)

        if self.stop_event.is_set():
            return
        if not handoff_seen or not flash_out.is_file() or not state_out.is_file():
            raise RuntimeError(f'原廠 OTA 解包未完成，請查看 {log_path}')

        BASE_DIR.mkdir(parents=True, exist_ok=True)
        shutil.move(str(flash_out), str(BASE_DIR / 'flash.bin'))
        shutil.move(str(state_out), str(BASE_DIR / 'flash.state'))
        shutil.move(str(emmc_img), str(BASE_DIR / 'emmc.img'))
        shutil.rmtree(tmp_dir, ignore_errors=True)
        self.add_log('sys', f'基礎映像已快取至 {BASE_DIR.relative_to(ROOT)}/，後續啟動可直接秒開。')

    def _prepare_session(self) -> Path:
        """從 runtime/base/ 複製乾淨 session 映像並套用裝置設定與階段 8c 完整周邊。"""
        self.set_status('booting', '準備映像中')
        SESSION_DIR.mkdir(parents=True, exist_ok=True)

        flash_dst = SESSION_DIR / 'flash.bin'
        state_dst = SESSION_DIR / 'flash.state'
        emmc_dst = SESSION_DIR / 'emmc.img'

        shutil.copyfile(BASE_DIR / 'flash.bin', flash_dst)
        shutil.copyfile(BASE_DIR / 'flash.state', state_dst)
        clone_mode = clone_or_sparse_copy(BASE_DIR / 'emmc.img', emmc_dst)

        _, PyFatFS = _fatfs()
        gps_patch: bytes | None = None
        has_wifi = False

        with PyFatFS(str(emmc_dst)) as fs:
            fs.makedirs('/NAND', recreate=True)

            # 標記觸控韌體已更新（避免每次開機跑觸控燒錄檢查）
            if fs.exists('/NAND/tpConfigFW.bin'):
                value = b'Disable'
                marker = struct.pack('<4sH7sI', b'REFW', len(value), value, zlib.crc32(value, 0xFFFFFFFF))
                with fs.openbin('/NAND/tpConfigFW.bin', 'r+') as tp:
                    tp.seek(128)
                    if len(tp.read(len(marker))) == len(marker):
                        tp.seek(128)
                        tp.write(marker)

            # 已啟用裝置（跳過首次配對精靈直接進錶面）
            private = bytearray(18)
            private[1] = 32                       # 預設時區 +8h
            private[4:8] = b'\x02\x01\x10\x00'    # keyFun
            private[13] = 1                       # used-device
            fs.writebytes('/NAND/private', bytes(private))

            # UI 顯示設定（亮屏秒數 + AOD）
            ui_conf_path = '/NAND/ui_setting.conf'
            if fs.exists(ui_conf_path):
                cfg = bytearray(fs.readbytes(ui_conf_path))
                if len(cfg) < 36 or struct.unpack_from('<I', cfg)[0] != 136:
                    cfg = self._default_ui_config()
            else:
                cfg = self._default_ui_config()
            if self.screen_seconds > 0:
                struct.pack_into('<H', cfg, 34, self.screen_seconds)
            if self.aod:
                if len(cfg) < 40:
                    cfg.extend(b'\x01\x01\x00\x00'[len(cfg) - 36:])
                cfg[0x27] = 1
            elif len(cfg) > 0x27:
                cfg[0x27] = 0
            fs.writebytes(ui_conf_path, bytes(cfg))

            has_wifi = all(fs.isfile(p) for p in WIFI_RESOURCES)
            if fs.isfile(GNSS_RESOURCE):
                gps_patch = fs.readbytes(GNSS_RESOURCE)

        with self.state_lock:
            self.wifi_available = has_wifi
            self.gnss_available = gps_patch is not None

        rel = lambda p: os.path.relpath(p, ROOT)  # noqa: E731
        lines = [
            f'$flash_image = @{rel(flash_dst)}',
            f'$emmc_image = @{rel(emmc_dst)}',
            '$log_level = 3',
            'include @platform/watch_s1.resc',
            f'flash_ctrl LoadState "{state_dst.resolve()}"',
            'python "set_boot_app(True)"',
            # BES2500 COMM（階段 8c 預設）
            'logLevel 1 besComm',
            'besComm BootMode 1',
            'besComm TraceVibration true',
            'besComm SetDcReply 0x80a7 0x807e 0 0 true',
            'besComm SetDcReply 0x0088 0x0088 0 0 true',
            'besComm SetDcReply 0x02fe 0x02f8 0 0 true',
            'besComm Enabled true',
            # 實體鍵預設拉高（未按下）+ Parade 觸控
            'gpioPortE Drive 6 true',
            'gpioPortA Drive 3 true',
            'i2c2 AddParadeTouch gpioPortA gpioPortD',
            # 電源初始狀態
            f'i2c1 SetCW2218Measurement 0x64 {self.battery_soc} {soc_to_millivolts(self.battery_soc)} 315',
            f'i2c1 SetCharging {"true" if self.charging else "false"}',
        ]
        if has_wifi:
            lines.extend([
                'machine LoadPlatformDescription @platform/wifi-sdio.repl',
                'sdmmc2 SdioProfile 1',
                'sdmmc2 ConnectSdioHostWake gpioPortF',
                'logLevel 1 sdmmc2',
            ])
        if gps_patch is not None:
            patch_path = SESSION_DIR / 'gnss_patch.bin'
            patch_path.write_bytes(gps_patch)
            lines.extend([
                'include @peripherals/BCM57752_GNSS.cs',
                'machine LoadPlatformDescription @platform/gnss-spi.repl',
                'logLevel 1 gnss',
                f'gnss LoadPatch "{patch_path.resolve()}"',
                f'gnss NmeaEnabled {"true" if self.gnss_nmea else "false"}',
            ])
        lines.extend([
            'dsi PanelTearingEffect true',
            'dsi TrackPanelPower true',
            'emulation SetGlobalAdvanceImmediately false',
            'start',
        ])

        resc = SESSION_DIR / 'run.resc'
        resc.write_text('\n'.join(lines) + '\n')
        periphs = ['觸控', 'BES COMM']
        if has_wifi:
            periphs.append('Wi-Fi SDIO')
        if gps_patch is not None:
            periphs.append('GNSS SPI2')
        self.add_log('sys', f'映像已就緒（{clone_mode}），已掛載：{"、".join(periphs)}')
        return resc

    @staticmethod
    def _default_ui_config() -> bytearray:
        cfg = bytearray(36)
        struct.pack_into('<I', cfg, 0, 136)
        struct.pack_into('<H', cfg, 12, 513)
        cfg[15] = 22
        struct.pack_into('<I', cfg, 16, 16779008)
        cfg[24] = 1
        struct.pack_into('<HI', cfg, 26, 2305, 16782080)
        struct.pack_into('<H', cfg, 34, 5)
        return cfg

    def _bootstrap_and_boot(self) -> None:
        with self.lifecycle_lock:
            try:
                self._acquire_lock()
                if not self._base_ready():
                    self._provision_base()
                if self.stop_event.is_set():
                    return
                resc = self._prepare_session()
                self._launch_renode(resc)
            except Exception as exc:
                self.set_status('fault', '啟動失敗', error=str(exc))
                self.add_log('error', f'啟動失敗：{exc}')

    def _launch_renode(self, resc: Path) -> None:
        self._stop_renode_locked()

        with self.state_lock:
            self.session_gen += 1
            gen = self.session_gen
            self.error = None
            self.sim_time = 0.0
            self.sim_samples.clear()
            self.wall_anchor = time.monotonic()
            self.sim_anchor = 0.0
            self.user_paused = False
            self.pace_paused = False
            self.rtc_synced = False
            self.app_ready = False
            self.frame_pending = False
            self.frame_hash = b''
            self.pending_echo.clear()

        rel = os.path.relpath(resc, ROOT)
        master, slave = pty.openpty()
        # 設定超寬終端欄位數，避免長 monitor 指令（例如 SendDc payload）被 PTY 折行回顯
        try:
            fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', 40, 4096, 0, 0))
        except OSError:
            pass
        proc = subprocess.Popen(
            [str(self.renode_bin), '--disable-xwt', '--console', '--plain', '-e', f'include @{rel}'],
            cwd=ROOT,
            stdin=slave,
            stdout=slave,
            stderr=slave,
            close_fds=True,
        )
        os.close(slave)
        self.proc = proc
        self.master_fd = master
        self._update_lock(proc.pid)
        self.set_status('booting', '開機中')
        self.add_log('sys', f'Renode 已啟動（PID {proc.pid}）')

        threading.Thread(target=self._reader_loop, args=(gen, proc, master), daemon=True, name='emu-reader').start()
        threading.Thread(target=self._ticker_loop, args=(gen, proc), daemon=True, name='emu-ticker').start()

    def reboot(self, screen_seconds: int | None = None, aod: bool | None = None) -> None:
        if screen_seconds is not None:
            if screen_seconds < 0 or screen_seconds % 5 != 0 or screen_seconds > 300:
                raise ValueError('亮屏秒數需為 0–300 之間且為 5 的倍數')
            self.screen_seconds = screen_seconds
        if aod is not None:
            self.aod = bool(aod)

        def _do_reboot() -> None:
            with self.lifecycle_lock:
                if self.stop_event.is_set():
                    return
                self.add_log('sys', f'重新啟動模擬器（亮屏 {self.screen_seconds or "原廠"} 秒、AOD {"開" if self.aod else "關"}）')
                self._stop_renode_locked()
                try:
                    resc = self._prepare_session()
                    self._launch_renode(resc)
                except Exception as exc:
                    self.set_status('fault', '重啟失敗', error=str(exc))
                    self.add_log('error', f'重啟失敗：{exc}')

        threading.Thread(target=_do_reboot, daemon=True, name='emu-reboot').start()

    def _stop_renode_locked(self) -> None:
        for timer in list(self.release_timers.values()):
            timer.cancel()
        self.release_timers.clear()
        self.held_at.clear()

        proc = self.proc
        fd = self.master_fd
        self.proc = None
        self.master_fd = None

        if proc is not None and proc.poll() is None:
            if fd is not None:
                try:
                    os.write(fd, b'quit\n')
                except OSError:
                    pass
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
        self._update_lock(None)

    def stop(self) -> None:
        self.stop_event.set()
        with self.lifecycle_lock:
            self._stop_renode_locked()
        LOCK_FILE.unlink(missing_ok=True)

    # ---- 送指令到 Renode ----

    def send_raw(self, *commands: str, record: bool = False) -> bool:
        with self.cmd_lock:
            if self.proc is None or self.proc.poll() is not None or self.master_fd is None:
                return False
            payload = ''.join(c + '\n' for c in commands).encode('utf-8')
            with self.state_lock:
                for c in commands:
                    self.pending_echo.append(c.strip())
            if record:
                for c in commands:
                    self.add_log('cmd', c)
            try:
                os.write(self.master_fd, payload)
                return True
            except OSError:
                return False

    # ---- Renode 輸出讀取與事件解析 ----

    def _reader_loop(self, gen: int, proc: subprocess.Popen, master_fd: int) -> None:
        pending = ''
        with open(SESSION_DIR / 'renode.log', 'w', buffering=1) as logf:
            while not self.stop_event.is_set():
                try:
                    ready, _, _ = select.select([master_fd], [], [], 0.5)
                except (OSError, ValueError):
                    break
                if not ready:
                    if proc.poll() is not None:
                        break
                    continue
                try:
                    chunk = os.read(master_fd, 65536).decode('utf-8', 'replace')
                except OSError:
                    break
                if not chunk:
                    break
                pending += chunk.replace('\r\n', '\n')
                *lines, pending = pending.split('\n')
                for line in lines:
                    logf.write(line + '\n')
                    self._handle_line(gen, line)

        with self.state_lock:
            if self.session_gen == gen and self.phase not in ('fault', 'stopped'):
                self.phase = 'stopped'
                self.status_text = 'Renode 已結束'

    def _handle_line(self, gen: int, raw_line: str) -> None:
        line = ANSI_RE.sub('', raw_line).replace('\r', '')
        m = re.search(r'@@EV (\w+) ?(.*)$', line)
        if m:
            kind, text = m.groups()
            if kind == 'SIMTIME':
                try:
                    now = float(text)
                except ValueError:
                    return
                with self.state_lock:
                    if self.session_gen != gen:
                        return
                    self.sim_time = now
                    self.sim_samples.append((time.monotonic(), now))
                return
            if kind == 'FRAME':
                self._load_frame(gen)
                return
            if kind in ('ALOG', 'LOG'):
                self.add_log('fw', text)
                return
            if kind == 'BOOT':
                self.set_status('booting', '開機中')
                self.add_log('event', f'Reset ({text})')
                return
            if kind == 'HANDOFF':
                self.set_status('booting', '載入系統中')
                self.add_log('event', f'Bootloader 驗簽交接 ({text})')
                return
            if kind == 'APP_READY':
                with self.state_lock:
                    self.app_ready = True
                self.set_status('running', '執行中')
                self.add_log('event', 'GUI 系統就緒')
                return
            if kind == 'VIBRATION':
                with self.state_lock:
                    self.vibration_seq += 1
                    self.last_vibration = text
                self.add_log('event', f'震動觸發 ({text})')
                return
            if kind in ('FAULT', 'HALT', 'UNHANDLED'):
                self.set_status('fault', '韌體異常停止', error=f'{kind}: {text}')
                self.add_log('error', f'{kind}: {text}')
                return
            return

        stripped = line.strip()
        if not stripped:
            return

        with self.state_lock:
            if stripped in self.pending_echo:
                self.pending_echo.remove(stripped)
                return
            # 若 Renode 本身對超長指令折行回顯，濾掉屬於最近送出指令片段的行
            if any(stripped in cmd and len(stripped) >= 12 for cmd in self.pending_echo):
                return

        if any(k in line for k in ERROR_MARKERS) and not stripped.startswith('(') and 'non existing peripheral' not in line:
            with self.state_lock:
                if self.error is None:
                    self.error = stripped[:300]
            self.add_log('error', stripped[:300])
            return

        if not stripped.startswith(('[', '(', '@@EV')) and not stripped.startswith(POLL_PREFIXES):
            self.add_log('monitor', stripped[:300])

    def _load_frame(self, gen: int) -> None:
        ppm_path = SESSION_DIR / 'live.ppm'
        try:
            width, height, rgb = read_ppm_rgb(ppm_path)
            digest = hashlib.blake2b(rgb, digest_size=16).digest()
            with self.state_lock:
                if self.session_gen != gen:
                    return
                if digest != self.frame_hash:
                    png_bytes = rgb_to_png(width, height, rgb)
                    self.frame_hash = digest
                    self.frame_png = png_bytes
                    self.frame_id += 1
                self.frame_pending = False
        except (OSError, ValueError):
            with self.state_lock:
                if self.session_gen == gen:
                    self.frame_pending = False

    # ---- 週期輪詢：畫面、時間同步、實時節流 ----

    def _ticker_loop(self, gen: int, proc: subprocess.Popen) -> None:
        ppm_abs = (SESSION_DIR / 'live.ppm').resolve()
        while not self.stop_event.is_set() and proc.poll() is None:
            time.sleep(FRAME_POLL_SEC)
            with self.state_lock:
                if self.session_gen != gen:
                    return
                pending = self.frame_pending
                sim = self.sim_time
                user_paused = self.user_paused
                realtime = self.realtime
                rtc_synced = self.rtc_synced
                if not pending:
                    self.frame_pending = True

            cmds = [SIMTIME_CMD]
            if not pending:
                ppm_abs.unlink(missing_ok=True)
                cmds.extend([
                    f'dsi DumpPanel ltdc "{ppm_abs}"',
                    'python "emit(\'FRAME\', \'1\')"',
                ])

            if not rtc_synced and sim >= RTC_SYNC_AT:
                with self.state_lock:
                    self.rtc_synced = True
                self.sync_time(auto=True)

            if not user_paused:
                cmds.extend(self._compute_pacing(sim, realtime))

            self.send_raw(*cmds, record=False)

    def _compute_pacing(self, sim: float, realtime: bool) -> list[str]:
        if not realtime:
            with self.state_lock:
                if self.pace_paused:
                    self.pace_paused = False
                    return ['start']
            return []

        with self.state_lock:
            target = self.sim_anchor + (time.monotonic() - self.wall_anchor)
            ahead = sim - target
            if ahead > 0.8 and not self.pace_paused:
                self.pace_paused = True
                return ['pause']
            if ahead <= 0.15 and self.pace_paused:
                self.pace_paused = False
                return ['start']
        return []

    def _reset_pacing_anchor(self) -> None:
        with self.state_lock:
            self.wall_anchor = time.monotonic()
            self.sim_anchor = self.sim_time

    # ---- 互動操作 API ----

    def _schedule_input(self, source: str, ev: str, command: str) -> None:
        prev_timer = self.release_timers.pop(source, None)
        if prev_timer is not None:
            prev_timer.cancel()

        if ev == 'down':
            self.held_at[source] = time.monotonic()
            self.send_raw(command, record=True)
        elif ev == 'up':
            held_since = self.held_at.pop(source, 0.0)
            wait = MIN_HOLD_SEC - (time.monotonic() - held_since)
            if wait > 0:
                timer = threading.Timer(wait, self.send_raw, args=(command,), kwargs={'record': True})
                timer.daemon = True
                self.release_timers[source] = timer
                timer.start()
            else:
                self.send_raw(command, record=True)
        else:
            # move 移動事件不記錄進指令區避免洗版，只送至 Renode
            self.send_raw(command, record=False)

    def touch(self, ev: str, x: int, y: int) -> None:
        if ev not in ('down', 'move', 'up'):
            raise ValueError('invalid touch event')
        cx = min(max(int(x), 0), PANEL_SIZE - 1)
        cy = min(max(int(y), 0), PANEL_SIZE - 1)
        code = {'down': 1, 'move': 2, 'up': 3}[ev]
        self._schedule_input('touch', ev, f'i2c2 TouchPoint {cx} {cy} {code}')

    def button(self, key: str, ev: str) -> None:
        if key not in BUTTON_PINS or ev not in ('down', 'up'):
            raise ValueError('invalid button input')
        level = 'false' if ev == 'down' else 'true'
        self._schedule_input(key, ev, f'{BUTTON_PINS[key]} {level}')

    def doubletap(self) -> None:
        self.send_raw('i2c2 TouchDoubleTap', record=True)

    def update_power(
        self,
        *,
        charging: bool | None = None,
        phase: int | None = None,
        soc: int | None = None,
    ) -> None:
        cmds: list[str] = []
        with self.state_lock:
            if soc is not None:
                val = max(0, min(100, int(soc)))
                self.battery_soc = val
                mv = soc_to_millivolts(val)
                cmds.append(f'i2c1 SetCW2218Measurement 0x64 {val} {mv} 315')
            if charging is not None:
                self.charging = bool(charging)
                cmds.append(f'i2c1 SetCharging {"true" if self.charging else "false"}')
            if phase is not None:
                ph = max(1, min(5, int(phase)))
                self.charge_phase = ph
                if self.charging:
                    cmds.append(f'i2c1 SetChargePhase {ph}')
        if cmds:
            self.send_raw(*cmds, record=True)

    def push_notification(
        self,
        app_name: str,
        title: str,
        text: str,
        auto_wake: bool | None = None,
    ) -> None:
        cmds: list[str] = []
        with self.state_lock:
            if auto_wake is not None and bool(auto_wake) != self.notify_wake:
                self.notify_wake = bool(auto_wake)
                cmds.append(f'besComm SendDc 0x8119 0x8000 {1 if self.notify_wake else 0} ""')
            elif auto_wake is True:
                cmds.append('besComm SendDc 0x8119 0x8000 1 ""')
            self.notify_uid += 1
            uid = self.notify_uid

        now_tag = datetime.datetime.now().strftime('%Y%m%dT%H%M%S')
        mask, payload = encode_notify_push(
            app_id='com.watch.emulator',
            app_name=(app_name or '訊息')[:32],
            title=(title or '通知')[:64],
            text=(text or '')[:160],
            date=now_tag,
            uid=uid,
        )
        cmds.append(f'besComm SendDc 0x028c 0x8001 {mask:#06x} "{payload.hex()}"')
        self.send_raw(*cmds, record=True)

    def set_gnss_nmea(self, enabled: bool) -> None:
        with self.state_lock:
            if not self.gnss_available:
                raise ValueError('GNSS 周邊未掛載')
            self.gnss_nmea = bool(enabled)
        self.send_raw(f'gnss NmeaEnabled {"true" if self.gnss_nmea else "false"}', record=True)

    def sync_time(self, auto: bool = False) -> None:
        now = datetime.datetime.now().astimezone()
        rtc_str = now.strftime('%Y-%m-%d %H:%M:%S')
        bes_payload = encode_bes_time_sync(now).hex()
        cmds = [
            f'rtc SetDateTime "{rtc_str}"',
            f'besComm SendDc 0x007a 0x8001 0x0000 "{bes_payload}"',
        ]
        self.send_raw(*cmds, record=not auto)
        if auto:
            self.add_log('sys', f'已自動同步本機時間：{rtc_str}')

    def set_paused(self, paused: bool) -> None:
        with self.state_lock:
            self.user_paused = bool(paused)
            if not self.user_paused:
                self.pace_paused = False
                self.wall_anchor = time.monotonic()
                self.sim_anchor = self.sim_time
        self.send_raw('pause' if paused else 'start', record=True)

    def set_realtime(self, enabled: bool) -> None:
        with self.state_lock:
            self.realtime = bool(enabled)
            self.wall_anchor = time.monotonic()
            self.sim_anchor = self.sim_time
            was_pace_paused = self.pace_paused
            if not self.realtime:
                self.pace_paused = False
        if not enabled and was_pace_paused and not self.user_paused:
            self.send_raw('start', record=True)
        self.add_log('sys', f'實時限速：{"開啟（1.0× 上限）" if enabled else "關閉（全速執行）"}')

    def run_monitor_command(self, command: str) -> None:
        cmd = command.strip()
        if not cmd or '\n' in cmd or '\r' in cmd:
            raise ValueError('請輸入單行 monitor 指令')
        if cmd.lower() in ('quit', 'q'):
            raise ValueError('請在終端機按 Ctrl-C 關閉模擬器')
        self.send_raw(cmd, record=True)

    def snapshot(self, log_rev: int = -1) -> dict:
        with self.state_lock:
            samples = list(self.sim_samples)
            speed = None
            if len(samples) >= 2 and samples[-1][0] > samples[0][0]:
                speed = (samples[-1][1] - samples[0][1]) / (samples[-1][0] - samples[0][0])

            if log_rev == self.log_rev:
                logs_out = None
            else:
                merged = [entry.copy() for entry in self.fw_logs] + [entry.copy() for entry in self.ctrl_logs]
                merged.sort(key=lambda entry: entry['id'])
                logs_out = merged

            return {
                'phase': self.phase,
                'status': self.status_text,
                'error': self.error,
                'sim': round(self.sim_time, 2),
                'speed': round(speed, 2) if speed is not None else None,
                'frame_id': self.frame_id,
                'user_paused': self.user_paused,
                'pace_paused': self.pace_paused,
                'realtime': self.realtime,
                'app_ready': self.app_ready,
                'charging': self.charging,
                'charge_phase': self.charge_phase,
                'battery_soc': self.battery_soc,
                'battery_mv': soc_to_millivolts(self.battery_soc),
                'wifi_available': self.wifi_available,
                'gnss_available': self.gnss_available,
                'gnss_nmea': self.gnss_nmea,
                'notify_wake': self.notify_wake,
                'screen_seconds': self.screen_seconds,
                'aod': self.aod,
                'vibration_seq': self.vibration_seq,
                'last_vibration': self.last_vibration,
                'log_rev': self.log_rev,
                'logs': logs_out,
            }


# ---- HTTP Web Server ----

STATIC_FILES = {
    '/': ('index.html', 'text/html; charset=utf-8'),
    '/style.css': ('style.css', 'text/css; charset=utf-8'),
    '/app.js': ('app.js', 'application/javascript; charset=utf-8'),
}


def make_handler(emu: WatchEmulator, port: int):
    token = secrets.token_urlsafe(32)
    allowed_hosts = {f'127.0.0.1:{port}', f'localhost:{port}'}
    allowed_origins = {f'http://{h}' for h in allowed_hosts}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args) -> None:
            return

        def _trusted(self, require_post: bool = False) -> bool:
            if self.headers.get('Host', '') not in allowed_hosts:
                return False
            origin = self.headers.get('Origin')
            if origin is not None and origin not in allowed_origins:
                return False
            if require_post:
                if not self.headers.get('Content-Type', '').startswith('application/json'):
                    return False
                if not hmac.compare_digest(self.headers.get('X-Emulator-Token', ''), token):
                    return False
            return True

        def _send(self, code: int, body: bytes, content_type: str, extra_headers: dict[str, str] | None = None) -> None:
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            if extra_headers:
                for k, v in extra_headers.items():
                    self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if not self._trusted():
                return self._send(403, b'forbidden', 'text/plain; charset=utf-8')
            parsed = urlparse(self.path)
            path = parsed.path
            qs = parse_qs(parsed.query)

            if path in STATIC_FILES:
                filename, mime = STATIC_FILES[path]
                file_path = WEB_DIR / filename
                if not file_path.is_file():
                    return self._send(404, b'missing web asset', 'text/plain; charset=utf-8')
                data = file_path.read_bytes()
                if filename == 'index.html':
                    data = data.replace(b'__EMULATOR_TOKEN__', token.encode('ascii'))
                return self._send(200, data, mime)

            if path == '/api/state':
                rev = int(qs.get('rev', ['-1'])[0] or '-1')
                body = json.dumps(emu.snapshot(rev), ensure_ascii=False).encode('utf-8')
                return self._send(200, body, 'application/json; charset=utf-8')

            if path == '/api/frame.png':
                with emu.state_lock:
                    png = emu.frame_png
                if not png:
                    return self._send(404, b'', 'image/png')
                headers = None
                if qs.get('download') == ['1']:
                    ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
                    headers = {'Content-Disposition': f'attachment; filename="watch_s1_{ts}.png"'}
                return self._send(200, png, 'image/png', headers)

            return self._send(404, b'not found', 'text/plain; charset=utf-8')

        def do_POST(self) -> None:
            if not self._trusted(require_post=True):
                return self._send(403, b'forbidden', 'text/plain; charset=utf-8')
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if length > 65536:
                    raise ValueError('payload too large')
                raw = self.rfile.read(length) if length else b'{}'
                body = json.loads(raw.decode('utf-8'))
                path = urlparse(self.path).path

                if path == '/api/touch':
                    emu.touch(body['ev'], body['x'], body['y'])
                elif path == '/api/button':
                    emu.button(body['key'], body['ev'])
                elif path == '/api/doubletap':
                    emu.doubletap()
                elif path == '/api/power':
                    emu.update_power(
                        charging=body.get('charging'),
                        phase=body.get('phase'),
                        soc=body.get('soc'),
                    )
                elif path == '/api/notify':
                    emu.push_notification(
                        app_name=str(body.get('app_name', '訊息')),
                        title=str(body.get('title', '通知')),
                        text=str(body.get('text', '')),
                        auto_wake=body.get('auto_wake'),
                    )
                elif path == '/api/gnss':
                    emu.set_gnss_nmea(bool(body.get('enabled', True)))
                elif path == '/api/control':
                    action = body.get('action')
                    if action == 'pause':
                        emu.set_paused(True)
                    elif action == 'resume':
                        emu.set_paused(False)
                    elif action == 'realtime':
                        emu.set_realtime(bool(body.get('enabled', True)))
                    elif action == 'sync_time':
                        emu.sync_time(auto=False)
                    elif action == 'reboot':
                        emu.reboot(
                            screen_seconds=body.get('screen_seconds'),
                            aod=body.get('aod'),
                        )
                    else:
                        raise ValueError(f'unknown action: {action}')
                elif path == '/api/command':
                    emu.run_monitor_command(str(body.get('cmd', '')))
                elif path == '/api/logs/clear':
                    emu.clear_logs()
                else:
                    return self._send(404, b'not found', 'text/plain; charset=utf-8')

                return self._send(204, b'', 'text/plain; charset=utf-8')
            except (KeyError, ValueError, TypeError, json.JSONDecodeError) as exc:
                return self._send(400, str(exc).encode('utf-8'), 'text/plain; charset=utf-8')

    return Handler


def bind_http_server(emu: WatchEmulator) -> tuple[ThreadingHTTPServer, int]:
    last_err: OSError | None = None
    for port in range(DEFAULT_PORT, DEFAULT_PORT + MAX_PORT_TRIES):
        try:
            server = ThreadingHTTPServer(('127.0.0.1', port), make_handler(emu, port))
            return server, port
        except OSError as exc:
            last_err = exc
            if exc.errno not in (48, 98, 10048):  # EADDRINUSE (macOS/Linux/Win)
                raise
    raise SystemExit(f'無法綁定本機連接埠 {DEFAULT_PORT}–{DEFAULT_PORT + MAX_PORT_TRIES - 1}：{last_err}')


def main() -> int:
    _fatfs()
    renode_bin = find_renode()
    ota_path = find_ota_file()

    emu = WatchEmulator(renode_bin, ota_path)
    server, port = bind_http_server(emu)

    def _on_signal(*_) -> None:
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _on_signal)
    if hasattr(signal, 'SIGHUP'):
        signal.signal(signal.SIGHUP, _on_signal)

    emu.start_background()
    print(f'Xiaomi Watch S1 模擬器已啟動：http://127.0.0.1:{port}', flush=True)
    print(f'Renode：{renode_bin}', flush=True)
    print('按 Ctrl-C 結束模擬器。', flush=True)

    try:
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        print('\n正在關閉模擬器…', flush=True)
    finally:
        server.server_close()
        emu.stop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
