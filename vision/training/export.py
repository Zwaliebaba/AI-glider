"""Rounds a trained network to 8 bits, as the STM32N6 calculates, and writes it as ONNX for ST's tools.

    python export.py DATA NETWORK OUT.onnx

measure.py also takes the result, so it shows what the rounding costs.
"""
import sys
import tempfile
from pathlib import Path

import numpy as np
import torch
from onnxruntime.quantization import CalibrationDataReader, QuantFormat, QuantType, quantize_static

from measure import load
from pictures import CHECK, sequence_of
from train import prepare


class Pictures(CalibrationDataReader):
    def __init__(self, pictures):
        self.left = iter(pictures)

    def get_next(self):
        picture = next(self.left, None)
        return None if picture is None else {"picture": picture[None, None, :256, :896].astype(np.float32) / 255}


def main():
    data, trained, out = map(Path, sys.argv[1:4])
    network = load(trained)
    pictures, _, sequences, _ = prepare(data)
    with tempfile.TemporaryDirectory() as folder:
        whole = str(Path(folder) / "whole.onnx")
        torch.onnx.export(network, torch.zeros(1, 1, 256, 896), whole, input_names=["picture"], output_names=["answer"],
                          dynamic_axes={"picture": {2: "rows", 3: "columns"}}, opset_version=17, dynamo=False)
        quantize_static(whole, str(out), Pictures(pictures[sequences != CHECK][::30]), quant_format=QuantFormat.QDQ, per_channel=True,
                        activation_type=QuantType.QInt8, weight_type=QuantType.QInt8)


if __name__ == "__main__":
    main()
