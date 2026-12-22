# Third-party materials

## DROID

The [DROID robot platform](https://github.com/droid-dataset/droid/tree/33ae6a67274f36d2e29525b86f23a56616ef43a7) is an external dependency. This snapshot omits upstream source files and meshes. The installer reads the pinned Git objects and applies the local changes listed in `setup/droid_files.json`. It verifies the resulting SHA-256 digests and refuses to overwrite differing files. Keep generated files local.

We found no repository-wide license granting redistribution of the platform code or model assets at this revision. Dataset terms should not be assumed to cover software or meshes. Confirm permission for your intended use, including modifications, before distribution. This document grants no rights to upstream work.

## Project code

The snapshot does not assign a license to project contributions. Obtain clearance from the rights holders and choose a license for the material you own before public release. Check contributor permissions for local modifications and integration code. Dependencies installed separately remain subject to their own terms.

## Runtime dependencies

The installer obtains the ZED SDK, Miniconda and Python packages separately. Follow the vendor terms for your deployment. Confirm ownership and permission for the ROS 2 integration and camera metadata tools before publishing them.
