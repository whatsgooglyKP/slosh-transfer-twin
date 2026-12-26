FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    cmake g++ libeigen3-dev libgtest-dev pybind11-dev \
    python3 python3-pytest python3-numpy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src
COPY . .
RUN cmake -S . -B build -DCMAKE_CXX_COMPILER=g++ -DSLOSH_BUILD_PYTHON=ON \
    && cmake --build build -j \
    && ./build/slosh_tests

CMD ["./build/slosh_tests"]
