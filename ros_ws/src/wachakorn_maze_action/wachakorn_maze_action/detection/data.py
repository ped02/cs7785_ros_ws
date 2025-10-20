from collections.abc import Mapping

import os
import glob

IMAGE_FORMATS = {'PNG', 'png', 'JPG', 'jpg'}


def get_images_from_path(
    base_folder_path: str, class_id_map: Mapping[str, int]
):
    image_paths = []
    image_labels = []

    for extension in IMAGE_FORMATS:
        for image_path in glob.glob(
            os.path.join(base_folder_path, '*', f'*.{extension}')
        ):
            image_paths.append(image_path)

            image_class_name = os.path.split(os.path.dirname(image_path))[
                -1
            ].strip()

            image_labels.append(class_id_map[image_class_name])

    return image_paths, image_labels
