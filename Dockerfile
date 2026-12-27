FROM python:3.12-slim

# Dependencies only: the repository itself is bind-mounted at /workspace.
COPY requirements.txt /tmp/requirements.txt
RUN pip install --no-cache-dir --disable-pip-version-check --root-user-action=ignore \
    -r /tmp/requirements.txt

ENV PYTHONPATH=/workspace/src \
    PYTHONDONTWRITEBYTECODE=1 \
    MPLBACKEND=Agg \
    MPLCONFIGDIR=/tmp/matplotlib \
    HOME=/tmp
WORKDIR /workspace
