import time
import logging
import argparse

import numpy as np

import cv2 as cv

import torch

from data import get_images_from_path
from detector import Detector

logger = None


def setup_logger(verbose=False):
    global logger
    logger = logging.getLogger(__name__)
    stream_handler = logging.StreamHandler()
    logger.addHandler(stream_handler)
    if not verbose:
        logger.setLevel(logging.INFO)
    else:
        logger.setLevel(logging.DEBUG)


def get_confusion_matrix_string(confusion_matrix, class_names):
    """
    Parameters:
    confusion_matrix: np.ndarray[int, NxN]
        Rows (dim 0) is actual. Column (dim 1) is predicted
    """

    N = len(confusion_matrix)

    corner_block_string = 'A \ P'

    # Find Longest Class name + 2 space
    longest_name = max(class_names, key=len)
    longest_name_length = max(len(longest_name), len(corner_block_string))
    block_width = longest_name_length + 2

    header = (
        f' {corner_block_string:>{longest_name_length}} '
        + '|'
        + '|'.join(f' {name:>{longest_name_length}} ' for name in class_names)
        + '\n'
    )

    # Format string as a single message
    display_string = header
    for i, name in enumerate(class_names):
        display_string += (
            f'{name:<{block_width}}|'
            + '|'.join(
                f' {confusion_matrix[i,j]:>{longest_name_length}} '
                for j in range(N)
            )
            + '\n'
        )

    return display_string


def calculate_accuracy(confusion_matrix) -> float:
    return np.trace(confusion_matrix) / np.sum(confusion_matrix)


def main(
    source_directory: str,
    segment_model_path: str,
    classify_model_path: str,
    compile_models: bool,
    force_cpu: bool,
):
    if not force_cpu:
        device = (
            torch.device('cuda')
            if torch.cuda.is_available()
            else (
                torch.device('mps')
                if torch.mps.is_available()
                else torch.device('cpu')
            )
        )
    else:
        device = torch.device('cpu')

    logger.info(f'Running on: {device}')

    class_names = ['0', '1', '2', '3', '4', '5']
    class_id_map = {name: index for index, name in enumerate(class_names)}
    num_classes = len(class_names)

    detector = Detector(
        segment_model_path=segment_model_path,
        classify_model_path=classify_model_path,
        device=device,
        num_classes=num_classes,
        compile_models=compile_models,
    )

    # Get Images
    image_paths, image_labels = get_images_from_path(
        source_directory, class_id_map
    )

    # Warm up
    detector.warmup_model()

    # Matrix - Rows Actual Column Predicted
    confusion_matrix = np.zeros((num_classes, num_classes), dtype=int)

    inference_times = []
    for image_path, image_label in zip(image_paths, image_labels):
        image = cv.imread(image_path)
        image = cv.cvtColor(image, cv.COLOR_BGR2RGB)

        process_start_time = time.time()
        predicted_class = detector.detect(image)
        process_end_time = time.time()

        inference_times.append(process_end_time - process_start_time)

        # Update Confusion Matrix
        confusion_matrix[image_label][predicted_class] += 1

        if image_label != predicted_class:
            logger.info(
                f'[{image_path}] Actual: {image_label} Predicted: {predicted_class}'
            )

    inference_times = np.array(inference_times)

    logger.info(
        f'Inference Time - mean: {np.mean(inference_times):.4f} sec std: {np.std(inference_times):.4f} sec min: {np.min(inference_times):.4f} sec max: {np.max(inference_times):.4f}'
    )
    accuracy = calculate_accuracy(confusion_matrix)
    logger.info(f'Accuracy: {accuracy * 100 :.2f} %')
    logger.info(get_confusion_matrix_string(confusion_matrix, class_names))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()

    parser.add_argument(
        'src_dir',
        type=str,
        help='Path to source directory. Nested folder signify class.',
    )
    parser.add_argument(
        'segment_model_path', type=str, help='Path to segment model'
    )
    parser.add_argument(
        'classify_model_path', type=str, help='Path to classify model'
    )
    parser.add_argument(
        '-c', '--compile', action='store_true', help='Path to classify model'
    )
    parser.add_argument(
        '--force_cpu', action='store_true', help='Force to use cpu'
    )

    args = parser.parse_args()

    setup_logger()

    main(
        args.src_dir,
        args.segment_model_path,
        args.classify_model_path,
        args.compile,
        args.force_cpu,
    )
