# 监控串口信息 sudo python3 monitor_ttyTHS1.py
#!/usr/bin/env python3
"""
Serial Port Monitor for /dev/ttyTHS1
MAVROS-aware: MAVROS启动后立即记录，MAVROS停止后退出
"""

import os
import sys
import time
import struct
import fcntl
import termios
import subprocess
import threading
import signal
from datetime import datetime
from collections import deque


DEVICE = "/dev/ttyTHS1"
BAUDRATE = 921600
MAX_BYTES_PER_SEC = BAUDRATE // 10
REFRESH_INTERVAL = 0.1

shutdown_requested = False

def signal_handler(sig, frame):
    global shutdown_requested
    shutdown_requested = True
    print(f"\n[{datetime.now().strftime('%H:%M:%S')}] Shutdown signal received", flush=True)

signal.signal(signal.SIGTERM, signal_handler)
signal.signal(signal.SIGINT, signal_handler)


def get_buffer_size_from_sysfs():
    """从sysfs读取缓冲区大小，不需要打开设备"""
    try:
        with open(f'/sys/class/tty/ttyTHS1/read_buf_len', 'r') as f:
            return int(f.read().strip())
    except:
        try:
            with open(f'/sys/class/tty/ttyTHS1/queue_size', 'r') as f:
                return int(f.read().strip())
        except:
            return 4096  # 默认值


def get_interrupt_count():
    """获取串口中断统计"""
    try:
        fd = os.open(DEVICE, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        buf = bytes(40)
        result = fcntl.ioctl(fd, termios.TIOCGICOUNT, buf)
        counts = struct.unpack('10I', result[:40])
        labels = ['cts', 'dsr', 'rng', 'dcd', 'rx', 'tx', 'frame',
                  'parity', 'overrun', 'buf_overrun']
        os.close(fd)
        return dict(zip(labels, counts))
    except Exception as e:
        # 失败返回None，让上层处理
        return None


def get_tty_buffer_stats():
    """获取TTY缓冲区当前使用量"""
    try:
        fd = os.open(DEVICE, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        
        # TIOCINQ - 输入队列字节数
        buf_in = struct.pack('I', 0)
        fcntl.ioctl(fd, termios.TIOCINQ, buf_in)
        in_queue = struct.unpack('I', buf_in)[0]
        
        # TIOCOUTQ - 输出队列字节数
        buf_out = struct.pack('I', 0)
        fcntl.ioctl(fd, termios.TIOCOUTQ, buf_out)
        out_queue = struct.unpack('I', buf_out)[0]
        
        os.close(fd)
        return {'in': in_queue, 'out': out_queue}
    except Exception as e:
        return None


def find_mavros_pid():
    """查找MAVROS进程PID"""
    patterns = ["mavros_node", "/opt/ros/humble/lib/mavros/mavros_node", "mavros"]
    for pattern in patterns:
        result = subprocess.run(['pgrep', '-f', pattern], 
                              capture_output=True, text=True, timeout=2)
        if result.returncode == 0 and result.stdout.strip():
            try:
                return int(result.stdout.strip().split('\n')[0])
            except:
                continue
    return None


def check_mavros_running():
    """检查MAVROS是否仍在运行"""
    return find_mavros_pid() is not None


class BufferMonitor:
    """实时缓冲区监控线程"""
    def __init__(self, stop_event):
        self.stop_event = stop_event
        self.buffer_history = deque(maxlen=50)
        self.current_buffer = 0
        self.lock = threading.Lock()
    
    def get_buffer_bytes(self):
        try:
            fd = os.open(DEVICE, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
            buf = struct.pack('I', 0)
            fcntl.ioctl(fd, termios.TIOCINQ, buf)
            bytes_avail = struct.unpack('I', buf)[0]
            os.close(fd)
            return bytes_avail
        except:
            return -1
    
    def run(self):
        while not self.stop_event.is_set():
            buf = self.get_buffer_bytes()
            with self.lock:
                self.current_buffer = buf
                if buf >= 0:
                    self.buffer_history.append(buf)
            time.sleep(REFRESH_INTERVAL)
    
    def get_stats(self):
        with self.lock:
            current = self.current_buffer
            peak = max(self.buffer_history) if self.buffer_history else 0
            avg = sum(self.buffer_history) // len(self.buffer_history) if self.buffer_history else 0
            return current, peak, avg


def main():
    global shutdown_requested
    
    print(f"[{datetime.now().strftime('%H:%M:%S')}] Monitor starting...", flush=True)
    
    # 检查设备
    if not os.path.exists(DEVICE):
        print(f"[ERROR] {DEVICE} not found", flush=True)
        return 1
    
    # 立即获取缓冲区大小（从sysfs，不打开设备）
    buffer_size = get_buffer_size_from_sysfs()
    print(f"[{datetime.now().strftime('%H:%M:%S')}] Buffer size: {buffer_size} bytes", flush=True)
    
    # 等待MAVROS启动（最多等30秒）
    print(f"[{datetime.now().strftime('%H:%M:%S')}] Waiting for MAVROS...", flush=True)
    wait_start = time.time()
    while not check_mavros_running():
        if time.time() - wait_start > 30:
            print(f"[ERROR] MAVROS not detected after 30s, exiting", flush=True)
            return 1
        time.sleep(0.5)
        if shutdown_requested:
            return 0
    
    mavros_pid = find_mavros_pid()
    print(f"[{datetime.now().strftime('%H:%M:%S')}] MAVROS detected (PID: {mavros_pid})", flush=True)
    
    # 启动后台监控线程（立即开始采样）
    stop_event = threading.Event()
    monitor_thread = BufferMonitor(stop_event)
    thread = threading.Thread(target=monitor_thread.run, daemon=True)
    thread.start()
    print(f"[{datetime.now().strftime('%H:%M:%S')}] Buffer monitor thread started", flush=True)
    
    # 打印表头
    print("=" * 100, flush=True)
    print(f"{'Time':10} | {'Rx B/s':8} | {'Tx B/s':8} | {'Util%':6} | "
          f"{'TTY_In':7} | {'In%':5} | {'Ovr':4} | {'BufO':5} | "
          f"{'CurBuf':7} | {'PeakBuf':7} | {'AvgBuf':7}", flush=True)
    print("-" * 100, flush=True)
    
    last_interrupts = None
    last_time = time.time()
    retry_count = 0
    
    try:
        while not shutdown_requested:
            # 检查MAVROS是否停止
            if not check_mavros_running():
                print(f"\n[{datetime.now().strftime('%H:%M:%S')}] MAVROS stopped, exiting...", flush=True)
                break
            
            time.sleep(1.0)
            current_time = time.time()
            elapsed = current_time - last_time
            
            # 获取统计数据（MAVROS占用设备时可能失败，重试）
            interrupts = get_interrupt_count()
            tty_buf = get_tty_buffer_stats()
            cur_buf, peak_buf, avg_buf = monitor_thread.get_stats()
            
            if interrupts is None:
                retry_count += 1
                if retry_count <= 3:
                    print(f"[{datetime.now().strftime('%H:%M:%S')}] Warning: Failed to read stats (retry {retry_count})", flush=True)
                continue
            else:
                if retry_count > 0:
                    print(f"[{datetime.now().strftime('%H:%M:%S')}] Stats reading resumed", flush=True)
                retry_count = 0
            
            if last_interrupts:
                # 计算速率
                rx_delta = interrupts['rx'] - last_interrupts['rx']
                tx_delta = interrupts['tx'] - last_interrupts['tx']
                rx_rate = int(rx_delta / elapsed)
                tx_rate = int(tx_delta / elapsed)
                total_rate = rx_rate + tx_rate
                util = min(100.0, (total_rate / MAX_BYTES_PER_SEC) * 100)
                
                # 格式化TTY缓冲区
                if tty_buf:
                    in_pct = (tty_buf['in'] / buffer_size) * 100
                    tty_str = f"{tty_buf['in']:7} | {in_pct:4.1f}%"
                else:
                    tty_str = f"{'N/A':7} | {'N/A':4}"
                
                # 格式化实时缓冲区
                if cur_buf >= 0:
                    buf_str = f"{cur_buf:7} | {peak_buf:7} | {avg_buf:7}"
                else:
                    buf_str = f"{'N/A':7} | {'N/A':7} | {'N/A':7}"
                
                t = datetime.now().strftime('%H:%M:%S')
                print(f"{t:10} | {rx_rate:8} | {tx_rate:8} | {util:6.2f} | "
                      f"{tty_str} | {interrupts['overrun']:4} | {interrupts['buf_overrun']:5} | "
                      f"{buf_str}", flush=True)
                
                # 告警
                if interrupts['overrun'] > last_interrupts['overrun']:
                    print(f"  ⚠ FIFO OVERRUN!", flush=True)
                if interrupts['buf_overrun'] > last_interrupts['buf_overrun']:
                    print(f"  ⚠ BUFFER OVERRUN!", flush=True)
            
            last_interrupts = interrupts
            last_time = current_time
            
    except KeyboardInterrupt:
        print(f"\n[{datetime.now().strftime('%H:%M:%S')}] Interrupted by user", flush=True)
    finally:
        stop_event.set()
        thread.join(timeout=1.0)
        print(f"[{datetime.now().strftime('%H:%M:%S')}] Monitor stopped", flush=True)
    
    return 0


if __name__ == "__main__":
    sys.exit(main())