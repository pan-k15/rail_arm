#!/usr/bin/env python3
"""Train YOLOv8 on the rendered images and store the weights where the picker looks for them.

train_detector.py --data datasets/items/data.yaml --epochs 40
"""
import argparse
import shutil
from pathlib import Path

from ultralytics import YOLO


def main():
    a = argparse.ArgumentParser()
    a.add_argument('--data', default='datasets/items/data.yaml')
    a.add_argument('--epochs', type=int, default=40)
    a.add_argument('--batch', type=int, default=8)
    a.add_argument('--base', default='yolov8n.pt', help='start weights; downloaded by ultralytics if missing')
    a.add_argument('--out', default='models/items.pt')
    args = a.parse_args()
    data = Path(args.data).resolve()
    model = YOLO(args.base)
    model.train(data=str(data), epochs=args.epochs, batch=args.batch, imgsz=640, workers=4, project=str(data.parent / 'runs'),
                name='train', exist_ok=True, plots=False, degrees=0.0, fliplr=0.5, flipud=0.5, hsv_v=0.4, hsv_s=0.4)
    m = model.val(data=str(data), plots=False, project=str(data.parent / 'runs'), name='val', exist_ok=True)
    print(f'mAP50 {m.box.map50:.3f}, mAP50-95 {m.box.map:.3f}')
    for i, c in enumerate(m.box.ap_class_index):
        print(f'  {m.names[int(c)]:12s} precision {m.box.p[i]:.3f} recall {m.box.r[i]:.3f}')
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy(model.trainer.best, out)
    print(f'weights: {out.resolve()}')


if __name__ == '__main__':
    main()
