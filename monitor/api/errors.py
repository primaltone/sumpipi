"""Consistent JSON API error responses."""

from flask import jsonify
from werkzeug.exceptions import HTTPException


class APIError(Exception):
    def __init__(self, code, message, status=400):
        super().__init__(message)
        self.code = code
        self.message = message
        self.status = status


def error_response(code, message, status):
    return jsonify({
        "schema_version": 1,
        "error": {
            "code": code,
            "message": message,
        },
    }), status


def register_error_handlers(app):

    @app.errorhandler(APIError)
    def handle_api_error(error):
        return error_response(
            error.code,
            error.message,
            error.status,
        )

    @app.errorhandler(HTTPException)
    def handle_http_error(error):
        response = error.get_response()

        response.data = app.json.dumps({
            "schema_version": 1,
            "error": {
                "code": error.name.lower().replace(" ", "_"),
                "message": error.description,
            },
        })

        response.content_type = "application/json"
        return response

    @app.errorhandler(Exception)
    def handle_unexpected_error(error):
        app.logger.exception("Unexpected API error")

        return error_response(
            "internal_error",
            "An internal API error occurred.",
            500,
        )
