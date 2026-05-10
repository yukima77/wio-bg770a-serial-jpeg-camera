# Wio BG770A Serial JPEG Camera

UART接続のJPEGカメラ（VC0706）で撮影し、
LTE-M（BG770A）を使ってSORACOM Harvest Filesにアップロードするサンプルです。

## Features

- UART JPEGカメラ対応
- LTE-M通信（BG770A）
- 画像をSORACOM Harvest Filesへアップロード
- 低消費電力設計（カメラ・モデム電源制御）

## Hardware

- Wio BG770A
- VC0706 Serial JPEG Camera

## Architecture

Camera → Wio → LTE-M → SORACOM Harvest Files
