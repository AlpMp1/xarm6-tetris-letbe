#pragma once

#include <atomic>
#include <functional>
#include <map>
#include <string>
#include <thread>

namespace letbe {
namespace http {

struct HttpRequest {
  std::string method;
  std::string path;
  std::string query;
  std::map<std::string, std::string> query_params;
  std::map<std::string, std::string> headers;
  std::string body;
  std::map<std::string, std::string> form;
};

struct HttpResponse {
  int status = 200;
  std::string content_type = "application/json; charset=utf-8";
  std::string body;
  std::map<std::string, std::string> headers;
};

using HttpHandler = std::function<HttpResponse(const HttpRequest&)>;

std::string UrlDecode(const std::string& text);
std::map<std::string, std::string> ParseUrlEncoded(const std::string& text);
std::string GuessMimeType(const std::string& path);

class SimpleHttpServer {
 public:
  SimpleHttpServer() = default;
  ~SimpleHttpServer();

  SimpleHttpServer(const SimpleHttpServer&) = delete;
  SimpleHttpServer& operator=(const SimpleHttpServer&) = delete;

  bool Start(int port, HttpHandler handler, std::string* error);
  void Stop();
  bool running() const { return running_; }
  int port() const { return port_; }

 private:
  void AcceptLoop();
  void HandleClient(int client_fd);

  std::atomic<bool> running_{false};
  int server_fd_ = -1;
  int port_ = 0;
  HttpHandler handler_;
  std::thread accept_thread_;
};

}  // namespace http
}  // namespace letbe
