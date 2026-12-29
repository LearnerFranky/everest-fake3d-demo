FROM espressif/idf:v6.1

# Install clang-format (Ubuntu 24.04 ships clang-format 18).
# gcc, g++, cmake, ninja, ccache, esptool v5.3.1, and qemu-system-xtensa
# are already pre-installed and world-readable in espressif/idf:v6.1.
RUN apt-get update \
    && apt-get install -y --no-install-recommends clang-format \
    && rm -rf /var/lib/apt/lists/*
