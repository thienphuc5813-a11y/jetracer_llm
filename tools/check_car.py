#!/usr/bin/env python3
"""What is installed on THIS car? Read-only: installs nothing, moves nothing.

    env -u PYTHONPATH python3 tools/check_car.py          # 1st terminal, no catkin source
    source ~/catkin_ws/devel/setup.bash && python tools/check_car.py --ros   # ROS side

Prints one line per item: OK / MISSING / note. Paste the output into NHAT_KY_LOI_JETRACER.md.
"""
from __future__ import print_function
import argparse
import glob
import os
import platform
import subprocess
import sys


def line(ok, name, note=''):
    print('%-8s %-28s %s' % ('OK' if ok is True else 'MISSING' if ok is False else str(ok), name, note))


def try_import(name, attr='__version__'):
    try:
        m = __import__(name)
        for part in name.split('.')[1:]:
            m = getattr(m, part)
        line(True, name, str(getattr(m, attr, '')))
        return m
    except Exception as e:                      # ImportError, or a broken native library
        line(False, name, type(e).__name__ + ': ' + str(e)[:80])
        return None


def run(cmd):
    try:
        return subprocess.check_output(cmd, shell=True, stderr=subprocess.STDOUT).decode('utf-8', 'replace').strip()
    except Exception as e:
        return 'ERROR ' + str(e)[:80]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ros', action='store_true', help='check the ROS side (run with python 2 after sourcing catkin)')
    a = ap.parse_args()
    print('python', sys.version.split()[0], platform.machine())
    print('jetpack/L4T:', run('head -n 1 /etc/nv_tegra_release 2>/dev/null') or '-')
    if a.ros:
        line(bool(os.environ.get('ROS_DISTRO')), 'ROS_DISTRO', os.environ.get('ROS_DISTRO', ''))
        for pkg in ('rplidar_ros', 'ydlidar_ros', 'ydlidar_ros_driver', 'rosbag', 'cv_bridge', 'gscam'):
            out = run('rospack find %s' % pkg)
            line(not out.startswith('ERROR') and '/' in out, 'rospack ' + pkg, out[:60])
        print('serial ports:', run('ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null') or 'none')
        print('lsusb:'); print(run('lsusb'))
        return
    cv2 = try_import('cv2')
    if cv2 is not None:
        bi = cv2.getBuildInformation()
        line('CUDA' if 'NVIDIA CUDA:                   YES' in bi else 'cpu', 'cv2 build', '')
        try:
            cv2.dnn.readNetFromONNX                 # exists from 3.4
            line(True, 'cv2.dnn ONNX', 'YOLOv8 ONNX needs about OpenCV >= 4.5.4')
        except AttributeError:
            line(False, 'cv2.dnn ONNX')
    try_import('numpy')
    torch = try_import('torch')
    if torch is not None:
        line(torch.cuda.is_available(), 'torch.cuda', torch.cuda.get_device_name(0) if torch.cuda.is_available() else '')
    try_import('torchvision')
    try_import('torch2trt', attr='__name__')
    try_import('tensorrt')
    try_import('pycuda.driver', attr='__name__')
    try_import('onnxruntime')
    try_import('onnx')
    try_import('jetcam', attr='__name__')
    try_import('jetracer.nvidia_racecar', attr='__name__')
    trtexec = [p for p in ('/usr/src/tensorrt/bin/trtexec',) + tuple(glob.glob('/usr/local/bin/trtexec')) if os.path.exists(p)]
    line(bool(trtexec), 'trtexec', trtexec[0] if trtexec else '')
    print('disk free:', run("df -h ~ | tail -n 1"))
    print('memory   :', run("free -m | sed -n 2p"))
    print('power    :', run('nvpmodel -q 2>/dev/null | head -n 2 | tr "\\n" " "') or '-')


if __name__ == '__main__':
    main()
