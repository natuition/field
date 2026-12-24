import argparse
import logging
import tempfile

from ui_api.logger import Logger

from .web import create_app


def main():
    parser = argparse.ArgumentParser(description="Robot without hardware for the phone page")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--data", help="directory of the fictional zones (default: temporary)")
    parser.add_argument("--speed", type=float, default=1.0, help="2 runs twice as fast")
    parser.add_argument("--language", default="fr", choices=("fr", "en", "nl", "de"))
    parser.add_argument("--allow-origin", action="append", default=[],
                        help="other address allowed to use this robot, repeatable")
    args = parser.parse_args()
    Logger.setLevel("INFO")
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    data = args.data or tempfile.mkdtemp(prefix="ui-simulator-")
    app, socketio = create_app(data, args.speed, args.allow_origin, args.language)
    Logger.create("Simulator").info("http://%s:%s/ui/", args.host, args.port)
    app.run(host=args.host, port=args.port, threaded=True, use_reloader=False)


if __name__ == "__main__":
    main()
