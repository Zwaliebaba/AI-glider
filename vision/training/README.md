# Training the network

Trains the network that marks obstacles, and measures how far it sees. The results are in [first-network.md](../../Design/first-network.md).

You need Python 3.13 and about 6 GB of disk space. On four processor cores, training takes about 20 minutes. A graphics card is not needed.

```
pip install torch timm numpy scipy pillow requests onnx onnxruntime

python kitti.py DATA 5               # every fifth picture for training, from the server of KITTI
python kitti.py DATA 1 8             # all pictures of the test street
# Then put the three archives named in pictures.py into DATA.

python train.py DATA network.pt --weights mobilenetv2_050.pt
python measure.py DATA network.pt
python export.py DATA network.pt network.onnx    # rounds to 8 bits, for ST's tools
python measure.py DATA network.onnx
```

`mobilenetv2_050.pt` holds the start weights. Load [the file from timm](https://github.com/huggingface/pytorch-image-models/releases/download/v0.1-weights/mobilenetv2_050-3d30d450.pth) once with `torch.load(..., weights_only=False)` and save it again, because the original has an old format.

| File | What it does |
| --- | --- |
| `kitti.py` | Fetches pictures and laser points, and scales them to our camera |
| `pictures.py` | Reads pictures and labels, and puts them into four classes: sky, ground, obstacle, trunk or post |
| `network.py` | The network: 0.5 million weights, 200 million multiplications per picture |
| `train.py` | Trains it |
| `measure.py` | Measures from how far it recognises trunks, posts and trees |
| `export.py` | Rounds it to 8 bits, as the STM32N6 calculates |

**Not for commercial use.** [KITTI](https://www.cvlibs.net/datasets/kitti/) and [SemanticKITTI](https://semantic-kitti.org/dataset.html) allow other use only, and that may well hold for a network trained on them too.
