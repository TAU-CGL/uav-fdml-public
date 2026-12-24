# UAV-FDML (ICRA 2025): localization of a UAV from a few downward distance measurements.
# Builds the project on Ubuntu 24.04 and repeats a part of the authors' simulation
# experiment, headless and on the CPU.
#
#   docker build -t uav-fdml .
#   docker run --rm uav-fdml                       # short run, 30 settings
#   docker run --rm -e SUBSET=full uav-fdml        # 184 settings, about one hour
#   docker run --rm uav-fdml ./experiment_accuracy --k 10 --epsilon 0.01 \
#       --environment /fdml/scans/labs/lab446.obj  # one setting
#
# -e PROGRAMS=released (or fixed, filter; separate several with commas) selects the programs.
# -e STRICT=1 makes the exit code cover all criteria.
# -v <dir>:/out -e DEMO_OUT=/out keeps the results (the folder must be writable).
FROM ubuntu:24.04

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake libfmt-dev libcgal-dev liblua5.4-dev \
        libglew-dev libsdl2-dev libassimp-dev libbullet-dev libglm-dev libcxxopts-dev \
        libboost-dev libboost-container-dev libboost-program-options-dev libboost-random-dev \
        zlib1g-dev python3 python-is-python3 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/uav-fdml
COPY CMakeLists.txt ./
COPY apps apps
COPY include include
COPY third-party third-party
COPY resources resources

# SKIP_PKG_RESOURCES=false packs the scenes into bin/fdml.dat, which the experiment reads.
ARG BUILD_JOBS=2
RUN cmake -B build -DCMAKE_BUILD_TYPE=Release -DSKIP_PKG_RESOURCES=false \
    && make -C build -j"${BUILD_JOBS}"

COPY docker/demo /opt/demo

# Two more programs, built from copies of the headers:
# - experiment_accuracy_cleaning ("filter"): the five lines at the end of localize() that are
#   commented out in the release are active. They drop the voxels that touch the map.
# - experiment_accuracy_fixed ("fixed"): the released method with docker/demo/suggested_fixes.patch,
#   which resets the success flag for each localization and allows k = 4.
RUN for name in cleaning fixed; do mkdir -p /opt/$name && cp -r include /opt/$name/; done \
    && sed -i '/\/\/ VoxelCloud clean;/,/\/\/ localization = clean;/s#// ##' \
        /opt/cleaning/include/fdml/fdml.h \
    && ! cmp -s include/fdml/fdml.h /opt/cleaning/include/fdml/fdml.h \
    && patch -d /opt/fixed -p1 < /opt/demo/suggested_fixes.patch \
    && for name in cleaning fixed; do \
        g++ -O3 -DNDEBUG -std=gnu++20 -frounding-math -fopenmp \
            -I/opt/$name/include -Iapps/experiments/include -Ithird-party/LightEngine3/le3/include \
            apps/experiments/src/experiment_accuracy.cpp -o bin/experiment_accuracy_$name \
            -Lthird-party/LightEngine3/lib -Wl,-rpath,/opt/uav-fdml/third-party/LightEngine3/lib \
            -lle3 -lfmt -lboost_program_options -lgmp -lmpfr || exit 1; \
    done

# The engine opens its .dat archives for reading and writing, so the user must own them.
RUN useradd --create-home fdml && chown -R fdml bin
USER fdml
WORKDIR /opt/uav-fdml/bin
CMD ["python3", "/opt/demo/run_demo.py"]
