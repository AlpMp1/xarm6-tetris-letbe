#include "letbe/simple_http_server.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <sstream>

namespace letbe {
namespace http {
namespace {

std::string ReasonPhrase(int status) {
  switch (status) {
    case 200:
      return "OK";
    case 400:
      return "Bad Request";
    case 404:
      return "Not Found";
    case 405:
      return "Method Not Allowed";
    case 409:
      return "Conflict";
    case 500:
      return "Internal Server Error";
    default:
      return "OK";
  }
}

std::string TrimAscii(std::string text) {
  auto not_space = [](unsigned char c) { return std::isspace(c) == 0; };
  text.erase(text.begin(), std::find_if(text.begin(), text.end(), not_space));
  text.erase(std::find_if(text.rbegin(), text.rend(), not_space).base(), text.end());
  return text;
}

std::string LowerAscii(std::string text) {
  for (char& c : text) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return text;
}

bool SendAll(int fd, const std::string& data) {
  std::size_t sent = 0;
  while (sent < data.size()) {
    const ssize_t n = ::send(fd, data.data() + sent, data.size() - sent, 0);
    if (n <= 0) {
      return false;
    }
    sent += static_cast<std::size_t>(n);
  }
  return true;
}

HttpResponse ErrorResponse(int status, const std::string& message) {
  HttpResponse response;
  response.status = status;
  response.content_type = "application/json; charset=utf-8";
  response.body = "{\"ok\":false,\"message\":\"" + message +
                  "\",\"data\":{},\"error_code\":\"http_error\"}";
  return response;
}

}  // namespace

std::string UrlDecode(const std::string& text) {
  std::string decoded;
  decoded.reserve(text.size());
  for (std::size_t i = 0; i < text.size(); ++i) {
    if (text[i] == '+') {
      decoded.push_back(' ');
      continue;
    }
    if (text[i] == '%' && i + 2 < text.size()) {
      const std::string hex = text.substr(i + 1, 2);
      char* end = nullptr;
      const long value = std::strtol(hex.c_str(), &end, 16);
      if (end != nullptr && *end == '\0') {
        decoded.push_back(static_cast<char>(value));
        i += 2;
        continue;
      }
    }
    decoded.push_back(text[i]);
  }
  return decoded;
}

std::map<std::string, std::string> ParseUrlEncoded(const std::string& text) {
  std::map<std::string, std::string> values;
  std::size_t start = 0;
  while (start <= text.size()) {
    const std::size_t amp = text.find('&', start);
    const std::string item =
        text.substr(start, amp == std::string::npos ? std::string::npos : amp - start);
    if (!item.empty()) {
      const std::size_t eq = item.find('=');
      const std::string key = UrlDecode(item.substr(0, eq));
      const std::string value =
          eq == std::string::npos ? std::string() : UrlDecode(item.substr(eq + 1));
      values[key] = value;
    }
    if (amp == std::string::npos) {
      break;
    }
    start = amp + 1;
  }
  return values;
}

std::string GuessMimeType(const std::string& path) {
  if (path.size() >= 5 && path.substr(path.size() - 5) == ".html") {
    return "text/html; charset=utf-8";
  }
  if (path.size() >= 4 && path.substr(path.size() - 4) == ".css") {
    return "text/css; charset=utf-8";
  }
  if (path.size() >= 3 && path.substr(path.size() - 3) == ".js") {
    return "application/javascript; charset=utf-8";
  }
  if (path.size() >= 4 && path.substr(path.size() - 4) == ".jpg") {
    return "image/jpeg";
  }
  if (path.size() >= 4 && path.substr(path.size() - 4) == ".png") {
    return "image/png";
  }
  return "application/octet-stream";
}

SimpleHttpServer::~SimpleHttpServer() {
  Stop();
}

bool SimpleHttpServer::Start(int port, HttpHandler handler, std::string* error) {
  if (running_) {
    if (error != nullptr) {
      *error = "server already running";
    }
    return false;
  }
  handler_ = std::move(handler);
  port_ = port;

  server_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (server_fd_ < 0) {
    if (error != nullptr) {
      *error = std::string("socket failed: ") + std::strerror(errno);
    }
    return false;
  }

  int enabled = 1;
  ::setsockopt(server_fd_, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled));

  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port = htons(static_cast<uint16_t>(port));
  if (::bind(server_fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) {
    if (error != nullptr) {
      *error = std::string("bind failed: ") + std::strerror(errno);
    }
    ::close(server_fd_);
    server_fd_ = -1;
    return false;
  }
  if (::listen(server_fd_, 16) < 0) {
    if (error != nullptr) {
      *error = std::string("listen failed: ") + std::strerror(errno);
    }
    ::close(server_fd_);
    server_fd_ = -1;
    return false;
  }

  running_ = true;
  accept_thread_ = std::thread(&SimpleHttpServer::AcceptLoop, this);
  return true;
}

void SimpleHttpServer::Stop() {
  if (!running_) {
    return;
  }
  running_ = false;
  if (server_fd_ >= 0) {
    ::shutdown(server_fd_, SHUT_RDWR);
    ::close(server_fd_);
    server_fd_ = -1;
  }
  if (accept_thread_.joinable()) {
    accept_thread_.join();
  }
}

void SimpleHttpServer::AcceptLoop() {
  while (running_) {
    const int client_fd = ::accept(server_fd_, nullptr, nullptr);
    if (client_fd < 0) {
      if (running_) {
        continue;
      }
      break;
    }
    std::thread(&SimpleHttpServer::HandleClient, this, client_fd).detach();
  }
}

void SimpleHttpServer::HandleClient(int client_fd) {
  std::string raw;
  char buffer[4096];
  while (raw.find("\r\n\r\n") == std::string::npos && raw.size() < 1024 * 1024) {
    const ssize_t n = ::recv(client_fd, buffer, sizeof(buffer), 0);
    if (n <= 0) {
      ::close(client_fd);
      return;
    }
    raw.append(buffer, static_cast<std::size_t>(n));
  }

  const std::size_t header_end = raw.find("\r\n\r\n");
  if (header_end == std::string::npos) {
    const HttpResponse response = ErrorResponse(400, "malformed request");
    std::ostringstream out;
    out << "HTTP/1.1 " << response.status << " " << ReasonPhrase(response.status)
        << "\r\nContent-Type: " << response.content_type
        << "\r\nContent-Length: " << response.body.size()
        << "\r\nConnection: close\r\n\r\n"
        << response.body;
    SendAll(client_fd, out.str());
    ::close(client_fd);
    return;
  }

  HttpRequest request;
  std::stringstream header_stream(raw.substr(0, header_end));
  std::string request_line;
  std::getline(header_stream, request_line);
  if (!request_line.empty() && request_line.back() == '\r') {
    request_line.pop_back();
  }
  std::stringstream request_line_stream(request_line);
  std::string target;
  std::string version;
  request_line_stream >> request.method >> target >> version;
  const std::size_t query_pos = target.find('?');
  request.path = query_pos == std::string::npos ? target : target.substr(0, query_pos);
  request.query = query_pos == std::string::npos ? std::string() : target.substr(query_pos + 1);
  request.query_params = ParseUrlEncoded(request.query);

  std::string line;
  int content_length = 0;
  while (std::getline(header_stream, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    const std::size_t colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    const std::string key = LowerAscii(TrimAscii(line.substr(0, colon)));
    const std::string value = TrimAscii(line.substr(colon + 1));
    request.headers[key] = value;
    if (key == "content-length") {
      content_length = std::max(0, std::atoi(value.c_str()));
    }
  }

  request.body = raw.substr(header_end + 4);
  while (static_cast<int>(request.body.size()) < content_length) {
    const ssize_t n = ::recv(client_fd, buffer, sizeof(buffer), 0);
    if (n <= 0) {
      break;
    }
    request.body.append(buffer, static_cast<std::size_t>(n));
  }
  if (static_cast<int>(request.body.size()) > content_length && content_length >= 0) {
    request.body.resize(static_cast<std::size_t>(content_length));
  }

  const auto content_type = request.headers.find("content-type");
  if (content_type != request.headers.end() &&
      content_type->second.find("application/x-www-form-urlencoded") != std::string::npos) {
    request.form = ParseUrlEncoded(request.body);
  }

  HttpResponse response;
  try {
    response = handler_ ? handler_(request) : ErrorResponse(500, "no handler");
  } catch (const std::exception& e) {
    response = ErrorResponse(500, e.what());
  }

  std::ostringstream output;
  output << "HTTP/1.1 " << response.status << " " << ReasonPhrase(response.status)
         << "\r\nContent-Type: " << response.content_type
         << "\r\nContent-Length: " << response.body.size()
         << "\r\nConnection: close\r\n";
  for (const auto& header : response.headers) {
    output << header.first << ": " << header.second << "\r\n";
  }
  output << "\r\n";
  const std::string headers = output.str();
  SendAll(client_fd, headers);
  SendAll(client_fd, response.body);
  ::close(client_fd);
}

}  // namespace http
}  // namespace letbe
