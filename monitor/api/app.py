"""SumpPi Flask application factory."""

from datetime import datetime, timezone

from flask import Flask, jsonify

from monitor.api.config import Config
from monitor.api.errors import register_error_handlers


def create_app(config=None):
    app = Flask(__name__, static_folder=None)

    app.config.from_object(Config)

    if config is not None:
        app.config.update(config)

    register_error_handlers(app)

    from monitor.api.routes.live import blueprint as live_blueprint
    app.register_blueprint(live_blueprint)

    from monitor.api.routes.water import blueprint as water_blueprint
    app.register_blueprint(water_blueprint)

    from monitor.api.routes.history import blueprint as history_blueprint
    from monitor.api.routes.weather import blueprint as weather_blueprint
    app.register_blueprint(history_blueprint)
    app.register_blueprint(weather_blueprint)

    from monitor.api.routes.alarms import blueprint as alarms_blueprint
    app.register_blueprint(alarms_blueprint)

    from monitor.api.routes.notes import blueprint as notes_blueprint
    app.register_blueprint(notes_blueprint)

    @app.after_request
    def response_headers(response):
        response.headers["Cache-Control"] = "no-store"
        response.headers["X-Content-Type-Options"] = "nosniff"
        return response

    @app.get("/api/v1")
    def api_index():
        return jsonify({
            "schema_version": 1,
            "name": "SumpPi",
            "api_version": "v1",
        })

    @app.get("/api/v1/health")
    def health():
        # Process liveness only. No database access.
        return jsonify({
            "schema_version": 1,
            "status": "ok",
            "scope": "api_process",
            "generated_at": datetime.now(
                timezone.utc
            ).isoformat(),
        })

    return app
