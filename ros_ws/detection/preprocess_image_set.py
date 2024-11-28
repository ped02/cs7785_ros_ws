import os
import glob
import logging
import shutil
import argparse
from typing import List, Tuple, Dict

ImageID = str
ImageLabel = str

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


def process_label_file_txt(
    label_file_txt_path,
) -> Tuple[Dict[ImageID, ImageLabel], List[ImageLabel]]:
    """
    Parameter
    ---------
    label_file_txt_path: str
        Path to label file txt

    Returns
    ---------
    image_id_label_mapping: Dict[ImageID, ImageLabel]
        mapping from iamge id to label

    image_label_list: List[ImageLabel]
        list of image label. Sorted by lexical
    """

    with open(label_file_txt_path, 'r') as f:
        labels_raw = f.read()

    image_id_label_mapping = {}
    image_label_set = set()

    for line_number, entry in enumerate(labels_raw.split('\n')):
        if len(entry) == 0:
            continue

        image_id, image_label = entry.split(',')

        image_id = image_id.strip()
        image_label = image_label.strip()

        if len(image_id) == 0:
            logger.warning(
                f"[{labels_raw}:{line_number}] Image ID empty - '{entry}'"
            )
            continue

        if len(image_label) == 0:
            logger.warning(
                f"[{labels_raw}:{line_number}] Image Label empty - '{entry}'"
            )
            continue

        if image_id in image_id_label_mapping:
            logger.warning(
                f"[{labels_raw}:{line_number}] Duplicate Image ID empty - '{entry}'"
            )
            continue

        image_id_label_mapping[image_id] = image_label

        image_label_set.add(image_label)

    image_label_list = sorted(list(image_label_set))

    return image_id_label_mapping, image_label_list


def main(
    source_folder: str,
    label_file_path: str,
    destination_root: str,
    allow_create: bool,
):
    image_id_label_mapping, image_label_list = process_label_file_txt(
        label_file_path
    )

    IMAGE_FORMATS = ['PNG', 'png', 'JPG', 'jpg']

    image_files = []

    for image_format in IMAGE_FORMATS:
        image_files.extend(
            glob.glob(os.path.join(source_folder, f'*.{image_format}'))
        )

    logger.info(f'{image_files=}')

    # Preprocess path
    if not os.path.exists(destination_root):
        # Create
        if allow_create:
            logger.info(f'Creating {destination_root}')
            os.makedirs(destination_root, exist_ok=True)
        else:
            logger.error(
                f"Destination Root '{destination_root}' does not exist"
            )
            return -1

    else:
        if not os.path.isdir(destination_root):
            # Error - Is not directory
            logger.error(
                f"Destination Root '{destination_root}' exist and is not directory"
            )

            return -1

    for image_label in image_label_list:
        image_folder = os.path.join(destination_root, image_label)

        if not os.path.isdir(image_folder):
            os.mkdir(image_folder)
        logger.info(f"Creating folder for label '{image_label}'")

    image_count = 0
    for image_file_path in image_files:
        image_file_name = os.path.basename(image_file_path)

        image_id, _ = os.path.splitext(image_file_name)

        if image_id not in image_id_label_mapping:
            logger.warning(f'[{image_file_path}] ID not found in label')
            continue

        image_label = image_id_label_mapping[image_id]

        shutil.copy2(
            image_file_path,
            os.path.join(destination_root, image_label, image_file_name),
        )
        image_count += 1

    logger.info(
        f'Copied {image_count} files of {len(image_label_list)} classes'
    )


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Copy dataset')
    parser.add_argument('src', type=str, help='Path to source directory')
    parser.add_argument('dst', type=str, help='Path to destination directory')
    parser.add_argument('label', type=str, help='Path to label file')
    parser.add_argument(
        '-c',
        action='store_true',
        help='Whether to create destination directory',
    )
    parser.add_argument('-v', action='store_true', help='Verbose mode')

    args = parser.parse_args()

    setup_logger(args.v)

    main(
        source_folder=args.src,
        label_file_path=args.label,
        destination_root=args.dst,
        allow_create=args.c,
    )
