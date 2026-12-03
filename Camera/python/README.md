# Camera YOLOv8 inference worker

RoadsideStation sends sampled JPEG frames to this Python process over stdin as JSON-lines. The worker returns normalized detection boxes over stdout. The Qt video capture thread remains independent; inference is sampled at up to 5 FPS and skipped when the IPC queue is backed up.

## Ubuntu 22.04 setup

Use the Python environment compatible with your installed NVIDIA driver/CUDA. Install a PyTorch build matching the machine's CUDA runtime first, following the official PyTorch selector, then:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
# Install torch/torchvision using the command appropriate for your CUDA/driver.
pip install -r Camera/python/requirements.txt
```

The first run downloads `yolov8n.pt` from Ultralytics if it is not already in the working directory/cache. Model weights are deliberately not committed. The worker automatically selects CUDA device 0 when PyTorch reports CUDA available, otherwise CPU.

## Initial model settings

- Model: YOLOv8n (COCO pretrained)
- Input: 640
- Confidence: 0.40
- Classes: person (0), bicycle (1), car (2), motorcycle (3), bus (5), truck (7)
- Qt samples up to 5 frames/second for inference; RTSP display continues independently.

This is a generic COCO model. It does not guarantee reliable recognition of electric bicycles, e-trikes, or all local traffic categories; domain-specific fine-tuning may be needed.
