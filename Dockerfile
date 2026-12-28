# A single static binary, so the runtime image is empty on purpose.
FROM golang:1.26 AS build
WORKDIR /src
COPY go.mod ./
COPY internal ./internal
COPY cmd ./cmd
RUN CGO_ENABLED=0 go build -buildvcs=false -trimpath -ldflags="-s -w" -o /stepgen ./cmd/stepgen \
 && go test ./...

FROM scratch
COPY --from=build /stepgen /stepgen
ENTRYPOINT ["/stepgen"]
