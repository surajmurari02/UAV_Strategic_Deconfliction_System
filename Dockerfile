# UAV Strategic Deconfliction System
# Production-quality Docker image

FROM python:3.11-slim

# Set environment variables
ENV PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    MPLBACKEND=Agg \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1

# Set working directory
WORKDIR /app

# Install system dependencies for matplotlib and video generation
RUN apt-get update && apt-get install -y --no-install-recommends \
    libfreetype6-dev \
    libpng-dev \
    ffmpeg \
    && rm -rf /var/lib/apt/lists/*

# Copy requirements first for better caching
COPY requirements.txt .

# Install Python dependencies
RUN pip install --no-cache-dir -r requirements.txt

# Copy application code
COPY . .

# Create output directory
RUN mkdir -p /app/output

# Run tests to verify build (will fail build if tests fail)
RUN python -m pytest tests/ -v --tb=short

# Default command: run demo scenarios
CMD ["python", "main.py", "--quick"]

# Alternative commands:
# Full demo with animations: CMD ["python", "main.py"]
# Presentation outputs: CMD ["python", "main.py", "--presentation"]
# Run tests only: CMD ["python", "-m", "pytest", "tests/", "-v"]
