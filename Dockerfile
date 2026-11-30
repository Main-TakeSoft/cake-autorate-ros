# syntax=docker/dockerfile:1
# cake-autorate-ros: obraz dla kontenera RouterOS (arm64; amd64 do testów).
# Kompilacja krzyżowa na platformie budującej (bez QEMU).

FROM --platform=$BUILDPLATFORM golang:1.26-alpine AS build
ARG TARGETOS
ARG TARGETARCH
ARG VERSION=dev
WORKDIR /src
COPY go.mod go.sum ./
RUN go mod download
COPY *.go ./
RUN CGO_ENABLED=0 GOOS=$TARGETOS GOARCH=$TARGETARCH \
    go build -trimpath -ldflags "-s -w -X main.version=$VERSION" -o /out/cake-autorate-ros .

# alpine (nie scratch): /container shell działa do diagnostyki.
FROM alpine:3.22
COPY --from=build /out/cake-autorate-ros /usr/local/bin/cake-autorate-ros
COPY config.ros.example.yaml /usr/share/cake-autorate-ros/config.ros.example.yaml
COPY LICENSE README.md README.upstream.md /usr/share/doc/cake-autorate-ros/
VOLUME /data
# Katalog nagrań w mount; argumenty z "cmd" RouterOS trafiają do programu.
ENTRYPOINT ["/bin/sh", "-c", "mkdir -p /data/rec && exec /usr/local/bin/cake-autorate-ros -config /data/config.yaml \"$@\"", "--"]
