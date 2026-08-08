# Vision Report Images

This folder is the default output directory for detailed vision pipeline images.

Generated file stages:

- `00_raw`: subscribed camera image
- `01_working`: image after optional mirror
- `02_preprocessed_kmeans`: image after k-means preprocessing, or original working image when k-means is disabled
- `03_gray`: grayscale image
- `04_otsu_binary`: raw OTSU binary output
- `05_inverted`: inverted binary image
- `06_final_mask`: final mask after morphology
- `07_topface`: optional top-face refinement mask
- `08_annotated`: final detection, classification, and selected pick points
