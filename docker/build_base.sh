#!/bin/bash

SCRIPT=$(readlink -f "$0")
SCRIPT_DIR=$(dirname "${SCRIPT}")

IMAGE=nano-ros2-orbslam3-base
VERSION=latest
USE_CACHE="1"
SYSTEM_ARCH=$(uname -m)
ARCH=arm64
TARGET_ROS_DISTRO=humble
DOCKERFILE=base.Dockerfile

# Help function
show_help() {
  echo "Usage: $0 [OPTIONS]"
  echo "Options:"
  echo "  -h    Show help information"
  echo "  -p    Platform; linux/amd64 or linux/arm64"
  echo "  -c    Use Cache"
  echo "  -t    Target build; dev,prod,test... Default=dev"
  echo "  -r    Target ROS2 Distro; humble or foxy. Default=humble"
  exit 0
}

if [[ "$1" == "-h" || "$1" == "--help" ]]; then
  show_help
fi



while getopts v:p:c:t:r: flag
do
    case "${flag}" in
        v) VERSION=${OPTARG};;
        p) PLATFORMS=${OPTARG};;
        c) USE_CACHE=${OPTARG};;
        t) TARGET_BUILD=${OPTARG};;
        r) TARGET_ROS_DISTRO=${OPTARG};;
    esac
done

if [ -z "${PLATFORMS}" ]; 
then
  case "$SYSTEM_ARCH" in
    x86_64) PLATFORMS="linux/amd64" ;;
    aarch64|arm64) PLATFORMS="linux/arm64" ;;
    *)
      echo "Unsupported host architecture: ${SYSTEM_ARCH}" >&2
      exit 1
      ;;
  esac
else
  echo "Building for platforms: ${PLATFORMS}"
fi

if [ -z "${TARGET_ROS_DISTRO}" ]; 
then
  echo "No ROS2 Distro defined. DEFAULT: ${TARGET_ROS_DISTRO}"  
else
  echo "Building for platforms: ${PLATFORMS}"
fi


case "$PLATFORMS" in
  linux/amd64) ARCH="amd64" ;;
  linux/arm64) ARCH="arm64" ;;
  *)
    echo "Unsupported platform: ${PLATFORMS}" >&2
    exit 1
    ;;
esac


# Check target build, default dev
if [ -z "$TARGET_BUILD" ]; then
  echo "No target build given... Default: dev"
  TARGET_BUILD="dev"
fi

echo -e "\n============================"
echo -e "Building with params:\n - PLATFORMS=${PLATFORMS}\n - USE CACHE=${USE_CACHE}\n - VERSION=${VERSION}\n - TARGET_BUILD=${TARGET_BUILD}"
echo -e "============================\n"


BUILD_ARGS=(
  --build-arg "TARGET_BUILD=${TARGET_BUILD}"
  --build-arg "ARCH=${ARCH}"
  --force-rm
  --progress=plain
  --platform "${PLATFORMS}"
  --file "${DOCKERFILE}"
  --tag "${IMAGE}:${VERSION}"
)

if [ "$USE_CACHE" == "1" ]; then
  echo "Building with Cache."

  docker build \
    "${BUILD_ARGS[@]}" \
    .

else
  echo "Building without Cache."

  docker build \
    "${BUILD_ARGS[@]}" \
    --no-cache \
    .
fi
