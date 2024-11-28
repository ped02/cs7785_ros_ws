import torch
import torch.nn as nn


class ResidualBlock(nn.Module):
    def __init__(
        self,
        in_channels,
        out_channels,
        kernel_size=3,
        stride=1,
        padding=1,
        dilation=1,
    ):
        super(ResidualBlock, self).__init__()
        self.conv1 = nn.Conv2d(
            in_channels, out_channels, kernel_size, stride, padding, dilation
        )
        self.relu = nn.ReLU()
        self.conv2 = nn.Conv2d(
            out_channels, out_channels, kernel_size, stride, padding, dilation
        )
        self.skip = nn.Conv2d(
            in_channels, out_channels, kernel_size=1, stride=1, padding=0
        )

    def forward(self, x):
        skip = self.skip(x)
        x = self.conv1(x)
        x = self.relu(x)
        x = self.conv2(x)
        return self.relu(x + skip)


class Model(nn.Module):
    def __init__(self, input_size, input_channels):
        """
        Args:
            input_size (tuple): (Height, Width) of the input image.
            input_channels (int): Number of input channels (e.g., 3 for RGB).
        """
        super(Model, self).__init__()

        self.input_size = input_size
        self.input_channels = input_channels

        # New feature blocks
        self.feature_blocks = nn.ModuleList()

        # Block 1: Input channels to 64
        self.feature_blocks.append(
            nn.Sequential(
                nn.Conv2d(
                    input_channels, 64, kernel_size=3, stride=1, padding=1
                ),
                nn.ReLU(),
                nn.MaxPool2d(kernel_size=2, stride=2),  # Downsample (H/2, W/2)
                nn.Dropout(0.3),  # Slightly reduce Dropout for better retention
            )
        )

        # Block 2: 64 -> 64 using Residual Block
        self.feature_blocks.append(
            nn.Sequential(
                ResidualBlock(
                    64, 64, kernel_size=3, stride=1, padding=1
                ),  # No downsample
                nn.MaxPool2d(kernel_size=2, stride=2),  # Downsample (H/4, W/4)
                nn.Dropout(0.3),
            )
        )

        # Block 3: 64 -> 32 using Dilated Convolutions
        self.feature_blocks.append(
            nn.Sequential(
                nn.Conv2d(
                    64, 32, kernel_size=3, stride=1, padding=2, dilation=2
                ),
                nn.ReLU(),
                nn.MaxPool2d(kernel_size=2, stride=2),  # Downsample (H/8, W/8)
                nn.Dropout(0.3),
            )
        )

        # Reconstruction Block
        self.reconstruction_blocks = nn.ModuleList()

        self.reconstruction_blocks.append(
            nn.Sequential(
                nn.ConvTranspose2d(
                    in_channels=32,
                    out_channels=16,
                    kernel_size=3,
                    stride=2,
                    padding=1,
                    output_padding=1,
                ),
                nn.ZeroPad2d((0, 0, 0, 1)),
                nn.ReLU(),
                nn.Dropout(0.3),
            )
        )

        self.reconstruction_blocks.append(
            nn.Sequential(
                nn.ConvTranspose2d(
                    in_channels=64 + 16,
                    out_channels=16,
                    kernel_size=3,
                    stride=2,
                    padding=1,
                    output_padding=1,
                ),
                nn.ReLU(),
                nn.Dropout(0.3),
            )
        )

        self.reconstruction_head = nn.Sequential(
            nn.Conv2d(64 + 16, 1, kernel_size=1, stride=1, padding=0),
            nn.Sigmoid(),
        )

    def forward(self, x):
        features = x
        features_chain = []
        for feature_block in self.feature_blocks:
            features = feature_block(features)
            features_chain.append(features)

        recon_features = features

        for i, recon_block in enumerate(self.reconstruction_blocks):
            recon_features = recon_block(recon_features)

            recon_features = torch.cat(
                (recon_features, features_chain[-2 - i]), dim=1
            )

        mask_prob = self.reconstruction_head(recon_features)

        output = {'mask': mask_prob}

        return output


class ClassifyModel(nn.Module):
    def __init__(self, input_size, input_channels, num_classes):
        """
        Args:
            input_size (tuple): (Height, Width) of the input image.
            input_channels (int): Number of input channels (e.g., 3 for RGB).
        """
        super(ClassifyModel, self).__init__()

        self.input_size = input_size
        self.input_channels = input_channels

        # New feature blocks
        self.feature_blocks = nn.ModuleList()

        # 3 x 64 x 64

        # Block 1: Input channels to 64
        self.feature_blocks.append(
            nn.Sequential(
                nn.Conv2d(
                    input_channels, 64, kernel_size=5, stride=1, padding=0
                ),
                nn.ReLU(),
                # nn.MaxPool2d(kernel_size=2, stride=2),  # Downsample (H/2, W/2)
                nn.BatchNorm2d(64),
                nn.Dropout(0.3),  # Slightly reduce Dropout for better retention
            )
        )

        # Block 2: 64 -> 64 using Residual Block
        self.feature_blocks.append(
            nn.Sequential(
                ResidualBlock(
                    64, 64, kernel_size=3, stride=1, padding=1
                ),  # No downsample
                nn.BatchNorm2d(64),
                nn.Dropout(0.3),
            )
        )

        # Block 3: 64 -> 32 using Dilated Convolutions
        self.feature_blocks.append(
            nn.Sequential(
                nn.Conv2d(
                    64, 128, kernel_size=3, stride=2, padding=2, dilation=2
                ),
                nn.ReLU(),
                nn.BatchNorm2d(128),
                # nn.MaxPool2d(kernel_size=2, stride=2),  # Downsample (H/8, W/8)
                nn.Dropout(0.3),
            )
        )

        self.feature_blocks.append(
            nn.Sequential(
                nn.Conv2d(
                    128, 256, kernel_size=3, stride=2, padding=2, dilation=2
                ),
                nn.ReLU(),
                nn.BatchNorm2d(256),
                nn.Dropout(0.3),
            )
        )

        # Classify Head
        self.classify_block = nn.Sequential(nn.Linear(256, num_classes))

    def forward(self, x):
        features = x
        for feature_block in self.feature_blocks:
            features = feature_block(features)

        features = nn.functional.max_pool2d(
            features, kernel_size=features.size()[2:]
        )
        features = features.squeeze(-1).squeeze(-1)

        output_logit = self.classify_block(features)
        output_prob = nn.functional.softmax(output_logit, dim=-1)

        return {'label': output_prob}
