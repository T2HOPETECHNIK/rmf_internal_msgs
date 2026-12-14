ARG TAG="latest"

###################################################################
FROM builder-rmf-web:$TAG

# Default env used for during build time of static react dashboard
# Note: When refer to the rmf_deployment_template, user just needs
#       to specify the correct 'DOMAIN_URL'
ARG DOMAIN_URL="cghromivplb00.shses.shs.com.sg"

ARG PUBLIC_URL="/dashboard"
ARG VITE_TRAJECTORY_SERVER="wss://${DOMAIN_URL}/trajectory"
ARG VITE_RMF_SERVER="https://${DOMAIN_URL}/rmf/api/v1"
ARG VITE_AUTH_PROVIDER="keycloak"
ARG VITE_KEYCLOAK_CONFIG='{"realm": "rmf-web", "clientId": "dashboard", "url" : "https://'${DOMAIN_URL}'/auth"}'

###################################################################

SHELL ["bash", "-c"]

# CGH resources (main.json, logos, robot icons) are served from <PUBLIC_URL>/resources/
RUN mkdir -p /opt/rmf/src/rmf-web/packages/rmf-dashboard-framework/examples/shared/public/resources
COPY /local-build/rmf-web/rmf-web/dashboard_resources/* /opt/rmf/src/rmf-web/packages/rmf-dashboard-framework/examples/shared/public/resources/

RUN . /opt/rmf/install/setup.bash 

WORKDIR /opt/rmf/src/rmf-web

RUN echo "DOMAIN_URL: $DOMAIN_URL"\ 
    && echo "VITE_TRAJECTORY_SERVER: $VITE_TRAJECTORY_SERVER"\
    && echo "VITE_RMF_SERVER: $VITE_RMF_SERVER"\
    && echo "VITE_AUTH_PROVIDER: $VITE_AUTH_PROVIDER"\
    && echo "VITE_KEYCLOAK_CONFIG: $VITE_KEYCLOAK_CONFIG"

ENV NODE_OPTIONS "--max_old_space_size=4096"

# CGH dashboard = rmf-dashboard-framework examples/keycloak (login); PUBLIC_URL and VITE_* args are read at build time
RUN cd /opt/rmf/src/rmf-web/packages/rmf-dashboard-framework && \
  pnpm run build:example examples/keycloak

###
FROM nginx:stable
COPY --from=0 /opt/rmf/src/rmf-web/packages/rmf-dashboard-framework/examples/keycloak/dist /usr/share/nginx/html/dashboard

SHELL ["bash", "-c"]
RUN echo -e 'server {\n\
  listen 80;\n\
  server_name localhost;\n\
\n\
  location / {\n\
    root /usr/share/nginx/html;\n\
    index index.html index.htm;\n\
    try_files $uri /dashboard/index.html;\n\
  }\n\
\n\
  error_page 500 502 503 504 /50x.html;\n\
  location = /50x.html {\n\
    root /usr/share/nginx/html;\n\
  }\n\
}\n' > /etc/nginx/conf.d/default.conf
