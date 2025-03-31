from copy import deepcopy

from api_server.default_config import config as default_config


config = deepcopy(default_config)
config["host"] = "0.0.0.0"
config["port"] = 8000
config["db_url"] = "postgres://rmf-web-rmf-server:rmf-web-rmf-server@rmf-web-rmf-server-db/rmf-web-rmf-server-20240527"
config["public_url"] = "https://cghromivplb00.shses.shs.com.sg/rmf/api/v1"
config["log_level"] = "INFO"
config["builtin_admin"] = "admin"
config["jwt_public_key"] = "/jwt-configmap/jwt-pub-key.pub"
config["oidc_url"] = "https://cghromivplb00.shses.shs.com.sg/auth/realms/rmf-web/.well-known/openid-configuration"
config["aud"] = "dashboard"
config["iss"] = "https://cghromivplb00.shses.shs.com.sg/auth/realms/rmf-web"
config["timezone"] = "Asia/Singapore"
config["keycloak_base_url"] = "http://keycloak:8080/auth"
#config["keycloak_base_url"] = "https://cghromivsapp01.ses.shsu.com.sg/auth/realms/rmf-web/protocol/openid-connect/token"
#config["keycloak_base_url"] = "https://cghromivplb00.shses.shs.com.sg/auth/"
config["keycloak_realm"] = "rmf-web"
config["keycloak_client_id"] = "users-client"
config["keycloak_client_secret"] = "13569cb4-1b7c-43d5-a795-ed5156dac9c8"
config["max_internal_websocket_connections"] = 5
