FROM nginxinc/nginx-unprivileged:1.27-alpine

COPY web/nginx.conf /etc/nginx/conf.d/default.conf
# nginx.conf returns 404 for build files that land in the web root.
COPY web/ /usr/share/nginx/html/

EXPOSE 8080
HEALTHCHECK --interval=30s --timeout=3s --start-period=5s --retries=3 \
  CMD wget -qO- "http://127.0.0.1:${PORT:-8080}/" >/dev/null || exit 1
CMD ["sh", "-c", "PORT_NUM=${PORT:-8080}; case \"$PORT_NUM\" in ''|*[!0-9]*) exit 1 ;; esac; [ \"$PORT_NUM\" -ge 1 ] && [ \"$PORT_NUM\" -le 65535 ] || exit 1; sed -i \"s/8080;/${PORT_NUM};/g\" /etc/nginx/conf.d/default.conf && exec nginx -g 'daemon off;'"]
