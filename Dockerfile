# syntax=docker/dockerfile:1
#
# goculus images. Build on the Raspberry Pi that runs them:
#
#   docker buildx build --build-context go-hailort=../go-hailort \
#     --build-context rpi-keyring=/usr/share/keyrings \
#     --build-arg HAILORT_VERSION=$(dpkg-query -W -f='${Version}' hailort) \
#     --target goculus-hailo -t goculus:hailo .
#
# - go-hailort isn't published yet: it comes as a named build context.
# - HailoRT comes from Raspberry Pi's archive, trusted with the host's own keyring
#   (raspberrypi-archive-keyring). The key published at archive.raspberrypi.com still
#   has a SHA-1 self-signature, which Debian trixie's apt rejects since February 2026.
# - HAILORT_VERSION must be the host's: the container's libhailort and the host's
#   hailo_pci driver have to match (goculus checks it at startup and says so).
#
# Targets: goculus-hailo (Hailo detector, arm64 with Raspberry Pi's HailoRT packages),
# goculus (no native detectors), test (runs the tests: docker build --target test).

ARG GO_VERSION=1.26
ARG HAILORT_VERSION=4.23.0

# Raspberry Pi's archive: the host's keyring, and the source entry.
FROM debian:trixie-slim AS rpi-apt
COPY --from=rpi-keyring raspberrypi-archive-keyring.pgp /raspberrypi-archive-keyring.pgp
RUN printf 'Types: deb\nURIs: http://archive.raspberrypi.com/debian/\nSuites: trixie\nComponents: main\nSigned-By: /usr/share/keyrings/raspberrypi-archive-keyring.pgp\n' > /raspi.sources

FROM golang:${GO_VERSION}-trixie AS build
ARG HAILORT_VERSION
ARG VERSION=dev
COPY --from=rpi-apt /raspberrypi-archive-keyring.pgp /usr/share/keyrings/
COPY --from=rpi-apt /raspi.sources /etc/apt/sources.list.d/
RUN apt-get update && apt-get install -y --no-install-recommends "hailort=${HAILORT_VERSION}" \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /src
COPY --from=go-hailort . go-hailort/
COPY . goculus/
RUN printf 'go 1.26.0\n\nuse (\n\t./goculus\n\t./go-hailort\n)\n' > go.work
WORKDIR /src/goculus
RUN --mount=type=cache,target=/go/pkg/mod --mount=type=cache,target=/root/.cache/go-build \
    go build -trimpath -ldflags "-s -w -X main.version=${VERSION}" -tags hailo -o /out/goculus-hailo ./cmd/goculus \
    && CGO_ENABLED=0 go build -trimpath -ldflags "-s -w -X main.version=${VERSION}" -o /out/goculus ./cmd/goculus

# docker build --target test …: the tests of both modules (no -race: ThreadSanitizer
# doesn't run on Raspberry Pi 5 kernels).
FROM build AS test
RUN apt-get update && apt-get install -y --no-install-recommends ffmpeg && rm -rf /var/lib/apt/lists/*
CMD ["sh", "-c", "go test ./... && go vet -tags hailo ./... && cd ../go-hailort && go test ./..."]

FROM debian:trixie-slim AS goculus-hailo
ARG HAILORT_VERSION
COPY --from=rpi-apt /raspberrypi-archive-keyring.pgp /usr/share/keyrings/
COPY --from=rpi-apt /raspi.sources /etc/apt/sources.list.d/
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates ffmpeg "hailort=${HAILORT_VERSION}" \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /out/goculus-hailo /usr/local/bin/goculus
# HailoRT writes hailort.log to the working directory unless told otherwise, and keeps a
# cache in $HOME/.hailo: both go to /tmp (uid 1000 has no home here).
ENV HAILORT_LOGGER_PATH=/tmp HOME=/tmp
USER 1000:1000
WORKDIR /tmp
ENTRYPOINT ["goculus"]
CMD ["run", "-config", "/config/config.yaml"]

FROM debian:trixie-slim AS goculus
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates ffmpeg \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /out/goculus /usr/local/bin/goculus
USER 1000:1000
WORKDIR /tmp
ENTRYPOINT ["goculus"]
CMD ["run", "-config", "/config/config.yaml"]
