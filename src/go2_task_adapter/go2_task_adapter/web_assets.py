"""将 Go2 控制台扩展加载到公共网页。"""
from pathlib import Path
from urllib.parse import urlsplit

from ament_index_python.packages import get_package_share_directory


def make_web_server(console, base_url, token, **kwargs):
    assets = Path(get_package_share_directory('go2_task_adapter')) / 'web'
    # 启动即核对资源，避免网页只加载了一半才发现安装遗漏。
    script = b'\n'.join((assets / name).read_bytes() for name in ('plan.js', 'waypoint_heading.js'))
    css = (assets / 'plan.css').read_bytes()
    server = console.make_server(base_url, token, **kwargs)
    base_handler = server.RequestHandlerClass

    class Handler(base_handler):
        def do_GET(self):
            try:
                if self.path == '/app.js':
                    self.reply(200, (console.STATIC / 'app.js').read_bytes() + b'\n' + script, 'text/javascript')
                elif self.path == '/style.css':
                    self.reply(200, (console.STATIC / 'style.css').read_bytes() + b'\n' + css, 'text/css')
                elif urlsplit(self.path).path == '/display/plan.json' and not urlsplit(self.path).query:
                    self.display()
                else:
                    super().do_GET()
            except (BrokenPipeError, ConnectionResetError):
                pass
    server.RequestHandlerClass = Handler
    return server
