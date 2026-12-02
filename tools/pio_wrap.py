#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
pio_wrap.py —— 带 TLS 放行的 PlatformIO 启动器。

本机环境里 HTTPS_PROXY 指向一个会做中间人的本地代理，证书链不被 certifi 认可，
PlatformIO 的下载全部 SSLError -> 被包成 HTTPClientError("")（空消息，看不出原因）。

这里只做一件事：给 requests.Session.request 的 verify 默认值置 False，
让本次进程内的所有 HTTPS 请求跳过证书校验。改动只存在于本进程，不影响系统。

用法：
    python pio_wrap.py run -e moink
    python pio_wrap.py run -e moink -t upload
"""
import sys

import requests

_orig_request = requests.Session.request


def _request_noverify(self, method, url, **kwargs):
    kwargs.setdefault("verify", False)
    return _orig_request(self, method, url, **kwargs)


requests.Session.request = _request_noverify

from platformio.__main__ import main  # noqa: E402

if __name__ == "__main__":
    # main() 会把 sys.argv 整体换掉，再由 click 解析 sys.argv[1:]，
    # 所以 argv[0] 必须是程序名，否则第一个子命令会被当成程序名吃掉。
    sys.exit(main(["pio"] + sys.argv[1:]) or 0)
