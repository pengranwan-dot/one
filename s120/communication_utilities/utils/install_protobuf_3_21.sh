#!/usr/bin/env bash

set -euo pipefail

protobuf_version="3.21.5"
protobuf_prefix="/usr/local/protobuf_${protobuf_version}"
protobuf_archive="/tmp/protobuf-cpp-${protobuf_version}.tar.gz"
protobuf_source="/tmp/protobuf-${protobuf_version}"
protobuf_build="/tmp/protobuf-${protobuf_version}-build"

if [[ -x "${protobuf_prefix}/bin/protoc" && -f "${protobuf_prefix}/lib/libprotobuf.a" ]]; then
    installed_version=$("${protobuf_prefix}/bin/protoc" --version | awk '{print $2}')
    if [[ "${installed_version}" == "${protobuf_version}" ]] && \
       ! compgen -G "${protobuf_prefix}/lib/libprotobuf*.so*" > /dev/null; then
        exit 0
    fi
fi

if [[ ! -f "${protobuf_archive}" ]]; then
    curl -fsSL \
        "https://github.com/protocolbuffers/protobuf/releases/download/v21.5/protobuf-cpp-${protobuf_version}.tar.gz" \
        -o "${protobuf_archive}"
fi

rm -rf "${protobuf_source}" "${protobuf_build}"
tar -xzf "${protobuf_archive}" -C /tmp
cmake -S "${protobuf_source}" -B "${protobuf_build}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="${protobuf_prefix}" \
    -Dprotobuf_BUILD_TESTS=OFF \
    -Dprotobuf_BUILD_EXAMPLES=OFF \
    -Dprotobuf_BUILD_SHARED_LIBS=OFF
cmake --build "${protobuf_build}" --parallel "$(nproc)"
rm -rf "${protobuf_prefix}"
cmake --install "${protobuf_build}"

if [[ ! -f "${protobuf_prefix}/lib/libprotobuf.a" ]]; then
    echo "Static Protobuf archive was not installed at ${protobuf_prefix}/lib/libprotobuf.a" >&2
    exit 1
fi
if compgen -G "${protobuf_prefix}/lib/libprotobuf*.so*" > /dev/null; then
    echo "A shared Protobuf library was installed in ${protobuf_prefix}; refusing a non-static build" >&2
    exit 1
fi
