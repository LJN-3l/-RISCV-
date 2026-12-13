# Traffic light release verification

The final green-light worker was deployed as a separate camera process. The release gate required four consecutive green detections spanning at least 0.18 seconds. The 10-second automatic release timeout was disabled in the validated deployment.

Recorded offline replay summary: the negative clip produced zero release frames across 260 frames. The dim-green clip produced a release candidate after confirmation. These are sample replay results, not a general accuracy claim.

The published source includes the worker and fixed-stop integration. Vehicle serial numbers, deployment paths, network addresses, videos, and raw logs are intentionally omitted.
