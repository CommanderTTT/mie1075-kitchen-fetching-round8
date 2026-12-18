#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../runtime/env.bash"
unset PYTHONPATH
/usr/bin/python3 -m venv --without-pip --system-site-packages runtime/baseline_python
if ! runtime/learning_python/bin/python -m pip --version >/dev/null 2>&1; then
  /usr/bin/python3 -m venv --system-site-packages runtime/learning_python
fi
runtime/learning_python/bin/python -m pip install --index-url https://download.pytorch.org/whl/cu128 \
  torch==2.11.0+cu128 torchvision==0.26.0+cu128
runtime/learning_python/bin/python -m pip install -r env/learning_requirements.txt
runtime/learning_python/bin/python -c 'import torch, torchvision, ultralytics; assert torch.cuda.is_available(); print(torch.__version__,torchvision.__version__,ultralytics.__version__,torch.cuda.get_device_name(0))'
