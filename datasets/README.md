# Dataset registry

Raw recordings, extracted images, labels, and generated datasets are not stored
in Git. `manifest.yaml` records reproducibility metadata and artifact identifiers
for datasets shared by the team.

Each immutable dataset version should record its source recording, collection
scenario, sensor topics, annotation schema, train/validation/test split, artifact
checksum, and creator. Never replace an existing artifact under the same dataset
ID; create a new version instead.
