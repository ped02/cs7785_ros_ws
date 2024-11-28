# Image Classification

## Prerequisite
Install `requirements.txt`
```
python3 -m pip install -r requirements.txt
```

## Data Preparation
Image folder must have the following structure.
```
- Data
    - class 0
        <images>
    - class 1
        <images>
    ...
```

Supported file formats: `PNG, png, JPG, jpg`

`preprocess_image_set.py` utilty script can be used to transform data from folder with label file to the structure needed.

Usage:
```
python3 preprocess_image_set.py <source image directory> <destination directory> <path to label file>
```

Example:
```
python3 preprocess_image_set.py data/images data/test_data data/labels.txt -c
```

## Inference Script

Usage:
```
python3 detection/inference.py <image folder> <segment model path> <classify model path>
```

Example:
```
python3 detection/inference.py data_test detection/segment_model.py detection/classify_model.pt
```

Additionally can try `--compile` flag. Personally didnt try yet as MPS backend isnt supported.
