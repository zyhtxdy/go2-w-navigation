"""公共接口仓是外部依赖；不把公共源码或部署凭证拷进本仓。"""
import os
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root))
# 仅为本机测试发现已提供的参考仓；运行入口仍要求显式配置。
candidate = Path.home() / '下载/dog-task-api-main'
if not os.environ.get('DOG_TASK_API_ROOT') and (candidate / 'server/adapter/contract.py').is_file():
    os.environ['DOG_TASK_API_ROOT'] = str(candidate)
