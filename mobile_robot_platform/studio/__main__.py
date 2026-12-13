"""Run from the copied mobile_robot_platform directory."""
import argparse
import webbrowser

from .server import make_server


def main():
    parser = argparse.ArgumentParser(description="移动机器人工作台")
    parser.add_argument("--no-browser", action="store_true", help="只打印本机网址")
    parser.add_argument("--port", type=int, default=0, help="本机端口，默认自动分配")
    args = parser.parse_args()
    if not 0 <= args.port <= 65535:
        parser.error("端口范围为 0–65535")
    with make_server(args.port) as server:
        url = f"http://127.0.0.1:{server.server_port}/"
        print(f"移动机器人工作台  {url}  按 Ctrl+C 停止", flush=True)
        if not args.no_browser:
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
