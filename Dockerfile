# MSGD (Gao & Harle, ICRA 2017) -- replication image (Linux; upstream tested on macOS only)
#
# Builds the upstream MSGD back-end (Makefile, unchanged; link order overridden on the
# make command line) plus g2o 20170730_git (the g2o release of the paper's era) as the
# Gauss-Newton baseline used in the paper ("gn_var_cholmod").
#
# Build:
#   docker build --progress=plain -t osrr/chaogao-cam__msgd:demo .
# Run the demo (MSGD + g2o on all 19 shipped datasets, SS error vs ground truth,
# comparison with the values read from the paper/thesis plots):
#   docker run --rm --cpus=3 --name osrr_msgd osrr/chaogao-cam__msgd:demo
# Options (env): DATASETS="ENG-1 KX-1" (subset), ITERS=100, ODOM_INFO=10 (g2o odometry information)
# Results (per-dataset g2o files, CSV) are written to /out; mount it to keep them:
#   docker run --rm --cpus=3 -v $PWD/out:/out osrr/chaogao-cam__msgd:demo
# Run MSGD by hand:
#   docker run --rm -it osrr/chaogao-cam__msgd:demo msgd -in datasets/KX-1.g2o -out /out -v
FROM ubuntu:18.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates \
        libeigen3-dev libsuitesparse-dev python3 python3-numpy time \
    && rm -rf /var/lib/apt/lists/*

# g2o baseline (pinned to the 2017 release)
RUN git clone --depth 1 -b 20170730_git https://github.com/RainerKuemmerle/g2o.git /opt/g2o-src \
    && mkdir /opt/g2o-src/build && cd /opt/g2o-src/build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DG2O_BUILD_APPS=ON -DG2O_BUILD_EXAMPLES=OFF \
                -DG2O_USE_OPENGL=OFF -DCMAKE_INSTALL_PREFIX=/usr/local \
    && make -j3 && make install && ldconfig \
    && rm -rf /opt/g2o-src

COPY . /msgd
WORKDIR /msgd
# Upstream link line "-lmath -lslam" fails with GNU ld (libslam needs libmath, order
# matters on Linux, not on macOS ld64): override LIBS on the command line.
# msgd   = upstream flags (-g, no optimisation, as the Makefile ships)
# msgd_O2 = same code built with -O2 (for timing only)
RUN make clean >/dev/null 2>&1; make all LIBS="-L. -lslam -lmath" \
    && cp msgd /usr/local/bin/msgd \
    && make clean >/dev/null && make all LIBS="-L. -lslam -lmath" PRJCFLAGS="-O2" \
    && cp msgd /usr/local/bin/msgd_O2 && make clean >/dev/null \
    && chmod +x docker/run_demo.sh

CMD ["/msgd/docker/run_demo.sh"]
