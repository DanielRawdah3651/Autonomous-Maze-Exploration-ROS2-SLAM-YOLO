#!/usr/bin/env bash
echo "== 1. GPU device visible to WSL? =="
ls -l /dev/dxg || echo "No /dev/dxg: update WSL from PowerShell (wsl --update)"

echo "== 2. Installing Intel compute runtime =="
sudo apt update
sudo apt install -y intel-opencl-icd clinfo ocl-icd-libopencl1
sudo usermod -aG render,video $USER

echo "== 3. OpenCL sees the GPU? =="
clinfo | grep -E "Platform Name|Device Name" || echo "clinfo found no devices"

echo "== 4. OpenVINO =="
source ~/yolo_env/bin/activate
pip install -q openvino
python3 -c "import openvino as ov; d=ov.Core().available_devices; print('Devices:', d); print('GPU READY' if 'GPU' in d else 'GPU NOT AVAILABLE (CPU only)')"
