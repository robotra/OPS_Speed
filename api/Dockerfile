FROM python:3.13-slim
WORKDIR /app
COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY app ./app
ENV DB_PATH=/data/ops_speed.db PYTHONUNBUFFERED=1
EXPOSE 8000
# Owned by the app user, so a new named volume mounted here is writable. A bind mount (./data in
# docker-compose.yml) keeps the host directory's owner instead: see README.md, Deploy.
RUN mkdir -p /data && chown 1000:1000 /data
USER 1000:1000
CMD ["uvicorn", "--factory", "app.main:create_app_from_env", "--host", "0.0.0.0", "--port", "8000", "--no-access-log"]
