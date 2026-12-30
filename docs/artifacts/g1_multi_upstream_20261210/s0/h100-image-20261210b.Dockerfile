# Packages the S0 merge 53e68ac978 (fork main 3832d343fe + upstream 2e3d6a9508) changed in the
# dimos venv, on top of the image that passed fork main 101/101 (s0-base-01). no-deps, as in 20261208.
FROM jihun/dimos-a2-sim:20261208
RUN uv pip install --no-deps --python /opt/venv/dimos/bin/python pygame-ce==2.5.8 simplejpeg==1.10.1 dimos-viewer==0.32.0a3 open3d==0.20.0 pymavlink==2.4.50 && chmod -R a+rwX /opt/venv
# open3d 0.20 loads libusb-1.0 at import; 0.19 did not.
USER root
RUN apt-get update -qq && apt-get install -y -qq --no-install-recommends libusb-1.0-0 && rm -rf /var/lib/apt/lists/*
