#!/usr/bin/env python3
"""Export YOLO11 (or custom-trained YOLO11/YOLOv8) .pt model to static ONNX (opset 13).

Run this on your Windows PC (recommended, avoids installing PyTorch on Jetson) or on Jetson:
    pip install ultralytics onnx
    python export_yolo11_onnx.py --weights yolo11n.pt --imgsz 640 --opset 13

Then copy the generated .onnx file to Jetson and compile to FP16 TensorRT via:
    ./build_trt_engine_jetson.sh ~/models/yolo11n.onnx ~/models/yolo11n_fp16.engine
"""

import argparse
import os
import shutil


def parse_args():
    parser = argparse.ArgumentParser(description='Export YOLO11/YOLOv8 weights to TensorRT-8.5-friendly ONNX.')
    parser.add_argument(
        '--weights',
        default='yolo11n.pt',
        help='Model weights name or path (e.g. yolo11n.pt, yolo11s.pt, or custom back-person .pt).',
    )
    parser.add_argument('--imgsz', type=int, default=640, help='Static square input resolution (default: 640).')
    parser.add_argument('--opset', type=int, default=13, help='ONNX opset version (13 is best for TensorRT 8.5).')
    parser.add_argument('--output', default='', help='Optional destination path for the exported .onnx file.')
    parser.add_argument('--simplify', action='store_true', help='Run onnxsim simplification if installed.')
    return parser.parse_args()


def main():
    args = parse_args()
    from ultralytics import YOLO

    model = YOLO(args.weights)
    exported = model.export(
        format='onnx',
        imgsz=args.imgsz,
        opset=args.opset,
        dynamic=False,
        simplify=args.simplify,
    )
    exported = str(exported)
    if args.output:
        out_dir = os.path.dirname(os.path.abspath(args.output))
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        # Ultralytics 默认就导出到当前目录的 yolo11n.onnx，
        # 若 --output 指向同一个文件，直接跳过复制（Windows 下自己复制自己会报 WinError 32）
        if os.path.abspath(exported) != os.path.abspath(args.output):
            shutil.copy2(exported, args.output)
        print('Exported ONNX saved to:', args.output)
    else:
        print('Exported ONNX saved to:', exported)


if __name__ == '__main__':
    main()
