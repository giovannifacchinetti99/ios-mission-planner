# The replay platform in one image: the viewer and the simulation server on
# the same address, so the viewer finds the server by itself.
#
#   docker build -f server/Dockerfile -t ios-replay --build-arg GIT_COMMIT=$(git rev-parse HEAD) .
#   docker run -p 8000:8000 ios-replay
#
# then open http://localhost:8000. See server/README.md to deploy it.

FROM node:22-slim AS viewer
WORKDIR /repo/web
COPY web/package.json web/package-lock.json ./
RUN npm ci
COPY web/ ./
RUN npx vite build

FROM mambaorg/micromamba:1.5.10-jammy
COPY --chown=$MAMBA_USER:$MAMBA_USER server/environment.yml /tmp/environment.yml
RUN micromamba install -y -n base -f /tmp/environment.yml && micromamba clean --all --yes
ARG MAMBA_DOCKERFILE_ACTIVATE=1
WORKDIR /app
COPY --chown=$MAMBA_USER:$MAMBA_USER pyproject.toml README.md ./
COPY --chown=$MAMBA_USER:$MAMBA_USER src ./src
RUN pip install --no-deps --no-build-isolation .
COPY --from=viewer --chown=$MAMBA_USER:$MAMBA_USER /repo/web/dist /app/site

# the gallery of the website, simulated while the image is built (optional)
ARG WITH_GALLERY=0
COPY --chown=$MAMBA_USER:$MAMBA_USER gallery ./gallery
RUN if [ "$WITH_GALLERY" = "1" ]; then python -m ios_mission_planner.replay gallery gallery -o /app/site --workers 2; fi

ARG GIT_COMMIT=""
ENV IOS_GIT_COMMIT=$GIT_COMMIT \
    IOS_SERVER_SITE=/app/site \
    IOS_SERVER_CACHE=/app/cache \
    IOS_SERVER_WORKERS=2
EXPOSE 8000
CMD ["uvicorn", "ios_mission_planner.server.app:app", "--host", "0.0.0.0", "--port", "8000"]
