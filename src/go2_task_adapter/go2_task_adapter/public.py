"""加载外部公共接口仓的唯一契约，不复制服务端，不加载参考导航代码。"""
import importlib
import os
from pathlib import Path
import sys


def load_public():
    root = Path(os.environ.get('DOG_TASK_API_ROOT', '')).expanduser().resolve()
    for filename in ('server/adapter/contract.py', 'server/transport/shell.py'):
        if not (root / filename).is_file():
            raise RuntimeError('请设置 DOG_TASK_API_ROOT，指向 dog-task-api 项目根目录')
    sys.path.insert(0, str(root))
    contract = importlib.import_module('server.adapter.contract')
    shell = importlib.import_module('server.transport.shell')
    if (Path(contract.__file__).resolve() != root / 'server/adapter/contract.py' or
            Path(shell.__file__).resolve() != root / 'server/transport/shell.py' or
            contract.PROTOCOL != 'adapter.v1'):
        raise RuntimeError('公共接口版本或导入路径不一致')
    return contract, shell.AdapterShell


contract, AdapterShell = load_public()
