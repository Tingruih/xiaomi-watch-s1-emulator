# -*- coding: utf-8 -*-
# Renode (IronPython 2.7) firmware hooks for Xiaomi Watch S1 (1.4.174).
# Captures bootloader / application logs, boot milestones, and CPU faults via @@EV lines.
import re
import System

_FMT = re.compile(r'%[-+ 0#]*[0-9]*(?:\.[0-9]+)?(?:hh|h|ll|l|z|L)?[diouxXcspfFeEgG%]')

BOOT_APP = [False]
APP_READY_SEEN = [False]


def _machine():
    return emulationManager.CurrentEmulation.Machines[0]  # noqa: F821


def _cpu():
    return list(_machine().SystemBus.GetCPUs())[0]


def _reg(cpu, index):
    return int(cpu.GetRegister(index).RawValue) & 0xFFFFFFFF


def _cstr(cpu, addr, limit=200):
    out = []
    for i in range(limit):
        try:
            b = int(cpu.Bus.ReadByte(addr + i))
        except Exception:
            return '<%#x>' % addr
        if b == 0:
            break
        out.append(chr(b) if 32 <= b < 127 or b == 10 else '\\x%02x' % b)
    return ''.join(out)


def _printf(cpu, fmt, args):
    pos = [0]

    def word():
        i = pos[0]
        pos[0] += 1
        return args[i] if i < len(args) else 0

    def dword():
        if pos[0] & 1:
            pos[0] += 1
        lo = word()
        hi = word()
        return (hi << 32) | lo

    def sub(m):
        spec = m.group(0)
        if spec == '%%':
            return '%'
        conv = spec[-1]
        if conv in 'fFeEgG':
            bits = dword()
            if bits & (1 << 63):
                bits -= 1 << 64
            val = System.BitConverter.Int64BitsToDouble(System.Int64(bits))
            try:
                return re.sub(r'(hh|h|ll|l|z|L)', '', spec) % float(val)
            except Exception:
                return spec
        if 'll' in spec:
            val = dword()
            if conv in 'di' and val & (1 << 63):
                val -= 1 << 64
        else:
            val = word()
            if conv in 'di' and val & 0x80000000:
                val -= 1 << 32
        if conv == 's':
            return _cstr(cpu, val)
        if conv == 'c':
            return chr(val & 0xFF)
        if conv == 'p':
            return '%#x' % val
        clean = re.sub(r'(hh|h|ll|l|z)', '', spec)
        if conv == 'u':
            clean = clean[:-1] + 'd'
        try:
            return clean % val
        except Exception:
            return spec

    return _FMT.sub(sub, fmt)


def emit(kind, text):
    print('@@EV %s %s' % (kind, text))


def set_boot_app(on=True):
    BOOT_APP[0] = bool(on)


def _format_log(cpu, stack_words):
    fmt = _cstr(cpu, _reg(cpu, 1), 400)
    sp = _reg(cpu, 13)
    args = [_reg(cpu, 2), _reg(cpu, 3)] + [
        int(cpu.Bus.ReadDoubleWord(sp + 4 * i)) & 0xFFFFFFFF for i in range(stack_words)
    ]
    return ' | '.join(line.strip() for line in _printf(cpu, fmt, args).split('\n') if line.strip())


def on_reset_vector(cpu, pc):
    APP_READY_SEEN[0] = False
    emit('BOOT', 'reset handler pc=%#010x' % pc)


def on_log(cpu, pc):
    emit('LOG', _format_log(cpu, 8))


def on_handoff(cpu, pc):
    msp = int(cpu.Bus.ReadDoubleWord(0x08062000)) & 0xFFFFFFFF
    reset = int(cpu.Bus.ReadDoubleWord(0x08062004)) & 0xFFFFFFFF
    emit('HANDOFF', 'msp=%#010x reset=%#010x' % (msp, reset))
    if not BOOT_APP[0]:
        cpu.IsHalted = True


def on_never(cpu, pc):
    emit('HALT', 'never-get-here pc=%#010x' % pc)
    cpu.IsHalted = True


def on_boot_fault(cpu, pc):
    emit('FAULT', 'bootloader fault pc=%#010x lr=%#010x' % (pc, _reg(cpu, 14)))
    cpu.IsHalted = True


def on_app_start(cpu, pc):
    APP_READY_SEEN[0] = False
    emit('APPSTART', 'application reset handler pc=%#010x' % pc)


def on_app_ready(cpu, pc):
    if APP_READY_SEEN[0]:
        return
    APP_READY_SEEN[0] = True
    emit('APP_READY', 'pc=%#010x' % pc)


def on_app_log(cpu, pc):
    emit('ALOG', _format_log(cpu, 24))


def on_app_default_irq(cpu, pc):
    xpsr = int(cpu.Bus.ReadDoubleWord(0xE000ED04)) & 0x1FF
    emit('UNHANDLED', 'default irq exception=%d (irq=%d) lr=%#010x' % (xpsr, xpsr - 16, _reg(cpu, 14)))
    cpu.IsHalted = True


def on_app_fault(name):
    def hook(cpu, pc):
        sp = _reg(cpu, 13)
        try:
            frame = [int(cpu.Bus.ReadDoubleWord(sp + 4 * i)) & 0xFFFFFFFF for i in range(8)]
        except Exception:
            frame = []
        cfsr = int(cpu.Bus.ReadDoubleWord(0xE000ED28)) & 0xFFFFFFFF
        bfar = int(cpu.Bus.ReadDoubleWord(0xE000ED38)) & 0xFFFFFFFF
        stacked = ('stacked pc=%#010x lr=%#010x' % (frame[6], frame[5])) if frame else ''
        emit('FAULT', 'app %s pc=%#010x cfsr=%#010x bfar=%#010x %s' % (name, pc, cfsr, bfar, stacked))
        cpu.IsHalted = True
    return hook


FW_HOOKS = [
    # Bootloader (1.4.174)
    (0x080346AC, on_reset_vector),
    (0x0801FE00, on_log),
    (0x08005D8C, on_handoff),
    (0x08005F66, on_never),
    (0x08006122, on_boot_fault),
    (0x08006148, on_boot_fault),
    (0x0800616E, on_boot_fault),
    (0x08006194, on_boot_fault),
    (0x080061BA, on_boot_fault),
    # Application (1.4.174, vector table at 0x08062000)
    (0x08294DA8, on_app_start),
    (0x082737D0, on_app_ready),
    (0x082B4F20, on_app_log),
    (0x08294E0C, on_app_default_irq),
    (0x082AAF70, on_app_fault('HardFault')),
    (0x082AAFA2, on_app_fault('MemManage')),
    (0x082AAFC6, on_app_fault('BusFault')),
    (0x082AAFE6, on_app_fault('UsageFault')),
    (0x082AB006, on_app_fault('SecureFault')),
]


def install_fw_hooks():
    cpu = _cpu()
    for addr, fn in FW_HOOKS:
        cpu.AddHook(addr, fn)
