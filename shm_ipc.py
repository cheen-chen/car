#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""APS 系统跨进程共享内存 IPC 工具模块（兼容 Python 3.6+）。

采用“单写多读”通道设计：
1. LKS -> APS      (/dev/shm/aps_lks.dat)      : (servo_pos, timestamp)
2. APS -> Chassis  (/dev/shm/aps_cmd.dat)      : (servo_pos, motor_duty, seq, timestamp)
3. Chassis -> APS  (/dev/shm/aps_feedback.dat) : (signed_encoder_raw, motor_rpm, linear_vel, vesc_volt, timestamp)
"""

import mmap
import os
import struct
import threading

try:
    import fcntl
except ImportError:  # Windows 离线测试环境无 fcntl
    fcntl = None

DEFAULT_SERVO_POSITION = 1500

LKS_SHM_PATH = "/dev/shm/aps_lks.dat"
LKS_FORMAT = "=id"

LKS_EXT_SHM_PATH = "/dev/shm/aps_lks_ext.dat"
LKS_EXT_FORMAT = "=iifid"

CMD_SHM_PATH = "/dev/shm/aps_cmd.dat"
CMD_FORMAT = "=ifId"

FEEDBACK_SHM_PATH = "/dev/shm/aps_feedback.dat"
FEEDBACK_FORMAT = "=ifffd"

_LOCAL_LOCKS_GUARD = threading.Lock()
_LOCAL_LOCKS = {}


def _get_local_lock(path):
    key = os.path.abspath(path)
    with _LOCAL_LOCKS_GUARD:
        lock = _LOCAL_LOCKS.get(key)
        if lock is None:
            lock = threading.Lock()
            _LOCAL_LOCKS[key] = lock
        return lock


def _acquire_flock(file_obj, exclusive):
    if fcntl is not None:
        mode = fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH
        fcntl.flock(file_obj.fileno(), mode)


def _release_flock(file_obj):
    if fcntl is not None:
        fcntl.flock(file_obj.fileno(), fcntl.LOCK_UN)


class ShmChannel:
    """基于 mmap + flock 的定长共享内存通道（POSIX 下复用长驻句柄与 mmap 降低高频系统调用开销）。"""

    def __init__(self, path, fmt, default_values):
        self.path = path
        self.fmt = fmt
        self.size = struct.calcsize(fmt)
        self.default = tuple(default_values)
        if len(struct.unpack(fmt, struct.pack(fmt, *self.default))) != len(self.default):
            raise ValueError("default_values does not match struct format")
        self._cached_file = None
        self._cached_mm = None
        self._cached_writable = False
        self._cached_key = None

    def _close_cached_unlocked(self):
        if self._cached_mm is not None:
            try:
                self._cached_mm.close()
            except Exception:
                pass
            self._cached_mm = None
        if self._cached_file is not None:
            try:
                self._cached_file.close()
            except Exception:
                pass
            self._cached_file = None
        self._cached_writable = False
        self._cached_key = None

    def close(self):
        """释放本通道缓存的文件描述符与内存映射。"""
        local_lock = _get_local_lock(self.path)
        with local_lock:
            self._close_cached_unlocked()

    def __del__(self):
        self._close_cached_unlocked()

    def _ensure_mapped_unlocked(self, writable):
        """POSIX 环境下校验 inode 并按需打开/复用 mmap 句柄；文件被外部删除重建时自动重连。"""
        st = os.stat(self.path)
        if st.st_size < self.size:
            self._close_cached_unlocked()
            raise OSError("shared memory file truncated")
        key = (st.st_dev, st.st_ino)
        if (self._cached_mm is not None
                and self._cached_file is not None
                and self._cached_key == key
                and (not writable or self._cached_writable)):
            return self._cached_file, self._cached_mm

        self._close_cached_unlocked()
        mode = "r+b" if writable else "rb"
        access = mmap.ACCESS_WRITE if writable else mmap.ACCESS_READ
        f = open(self.path, mode)
        try:
            mm = mmap.mmap(f.fileno(), self.size, access=access)
        except Exception:
            f.close()
            raise
        self._cached_file = f
        self._cached_mm = mm
        self._cached_writable = bool(writable)
        self._cached_key = key
        return f, mm

    def init(self, reset=False):
        """确保共享内存文件存在且长度合法；reset=True 时重置为默认值。"""
        parent = os.path.dirname(self.path)
        if parent and not os.path.exists(parent):
            os.makedirs(parent)

        local_lock = _get_local_lock(self.path)
        with local_lock:
            self._close_cached_unlocked()
            fd = os.open(self.path, os.O_CREAT | os.O_RDWR, 0o666)
            try:
                with os.fdopen(fd, "r+b") as f:
                    _acquire_flock(f, exclusive=True)
                    try:
                        f.seek(0, os.SEEK_END)
                        current_size = f.tell()
                        if reset or current_size < self.size:
                            f.seek(0)
                            f.write(struct.pack(self.fmt, *self.default))
                            f.truncate(self.size)
                            f.flush()
                    finally:
                        _release_flock(f)
            except Exception:
                raise

    def write(self, *values):
        """原子写入一条完整结构体记录。"""
        packed = struct.pack(self.fmt, *values)
        if not os.path.exists(self.path) or os.path.getsize(self.path) < self.size:
            self.init(reset=False)

        local_lock = _get_local_lock(self.path)
        with local_lock:
            if fcntl is not None:
                f, mm = self._ensure_mapped_unlocked(writable=True)
                _acquire_flock(f, exclusive=True)
                try:
                    mm.seek(0)
                    mm.write(packed)
                finally:
                    _release_flock(f)
                return

            with open(self.path, "r+b") as f:
                _acquire_flock(f, exclusive=True)
                try:
                    mm = mmap.mmap(f.fileno(), self.size, access=mmap.ACCESS_WRITE)
                    try:
                        mm.seek(0)
                        mm.write(packed)
                        mm.flush()
                    finally:
                        mm.close()
                finally:
                    _release_flock(f)

    def read(self):
        """读取当前记录；文件不存在或损坏时返回默认值。"""
        if not os.path.exists(self.path):
            return self.default

        local_lock = _get_local_lock(self.path)
        with local_lock:
            try:
                if fcntl is not None:
                    f, mm = self._ensure_mapped_unlocked(writable=False)
                    _acquire_flock(f, exclusive=False)
                    try:
                        mm.seek(0)
                        raw = mm.read(self.size)
                    finally:
                        _release_flock(f)
                else:
                    if os.path.getsize(self.path) < self.size:
                        return self.default
                    with open(self.path, "rb") as f:
                        _acquire_flock(f, exclusive=False)
                        try:
                            mm = mmap.mmap(f.fileno(), self.size, access=mmap.ACCESS_READ)
                            try:
                                raw = mm.read(self.size)
                            finally:
                                mm.close()
                        finally:
                            _release_flock(f)
                if len(raw) < self.size:
                    return self.default
                return struct.unpack(self.fmt, raw)
            except (FileNotFoundError, OSError, ValueError, struct.error):
                self._close_cached_unlocked()
                return self.default


def create_lks_channel(path=LKS_SHM_PATH):
    """创建 LKS -> APS 视觉舵角通道。"""
    return ShmChannel(path, LKS_FORMAT, (DEFAULT_SERVO_POSITION, 0.0))


def create_lks_ext_channel(path=LKS_EXT_SHM_PATH):
    """创建 LKS -> APS 弯道舵角与终点横向白线检测扩展通道。"""
    return ShmChannel(path, LKS_EXT_FORMAT, (DEFAULT_SERVO_POSITION, 0, 0.0, 0, 0.0))


def create_cmd_channel(path=CMD_SHM_PATH):
    """创建 APS -> Chassis 控制指令通道。"""
    return ShmChannel(path, CMD_FORMAT, (DEFAULT_SERVO_POSITION, 0.0, 0, 0.0))


def create_feedback_channel(path=FEEDBACK_SHM_PATH):
    """创建 Chassis -> APS 编码器与电调状态反馈通道。"""
    return ShmChannel(path, FEEDBACK_FORMAT, (0, 0.0, 0.0, 0.0, 0.0))
