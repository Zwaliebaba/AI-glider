"""The network: MobileNetV2 at half width, as in the DeepLab that ST publishes for the STM32N6, with a small decoder.

It uses only layers that the neural processor of the STM32N6 calculates itself. One cell of the answer covers 4 by 4
pixels, so 320 by 300 pixels become 80 by 75 cells, close to what the simulator assumes.
"""
import timm
import torch
from torch import nn

from pictures import CLASSES


def separable(channels):
    return nn.Sequential(nn.Conv2d(channels, channels, 3, padding=1, groups=channels, bias=False), nn.BatchNorm2d(channels),
                         nn.ReLU6(), nn.Conv2d(channels, channels, 1, bias=False), nn.BatchNorm2d(channels), nn.ReLU6())


class Network(nn.Module):
    """fine: takes the full 640 pixels of the camera as four pictures of 320, so nearly at the cost of 320."""

    def __init__(self, fine=False, weights=None, width=48):
        super().__init__()
        self.fine = fine
        self.encoder = timm.create_model("mobilenetv2_050", features_only=True, out_indices=(1, 2, 3, 4))
        if weights:
            self.encoder.load_state_dict(torch.load(weights, map_location="cpu", weights_only=True), strict=False)
        first = self.encoder.conv_stem  # learned on colour pictures; ours are grey
        inputs = 4 if fine else 1
        grey = nn.Conv2d(inputs, first.out_channels, 3, stride=2, padding=1, bias=False)
        grey.weight.data = first.weight.data.sum(1, keepdim=True).repeat(1, inputs, 1, 1) / inputs
        self.encoder.conv_stem = grey
        self.sides = nn.ModuleList(nn.Conv2d(c, width, 1) for c in self.encoder.feature_info.channels())
        self.mixes = nn.ModuleList(separable(width) for _ in self.sides)
        self.answer = nn.Conv2d(width, CLASSES, 1)

    def forward(self, picture):
        """Takes camera pixels from 0 to 1, with sides that are a multiple of 64."""
        x = nn.functional.pixel_unshuffle(picture, 2) if self.fine else nn.functional.avg_pool2d(picture, 2)
        levels = self.encoder((x - 0.45) / 0.225)
        x = None
        for level, side, mix in reversed(list(zip(levels, self.sides, self.mixes))):
            y = side(level)
            x = mix(y if x is None else y + nn.functional.interpolate(x, scale_factor=2.0, mode="nearest"))
        return self.answer(x)
