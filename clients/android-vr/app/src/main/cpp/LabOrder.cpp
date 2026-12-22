// SPDX-License-Identifier: MPL-2.0

#include "LabOrder.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace lab
{

namespace
{

constexpr size_t kMaxOrderBytes = 1024;
constexpr int64_t kMaxAgeS = 120;
constexpr int64_t kMaxLengthS = 1500;
constexpr int64_t kMaxWarmupS = 600;

bool ReadFile(int file, std::string* text)
{
    char buffer[kMaxOrderBytes + 1];
    size_t size = 0;
    while (size < sizeof(buffer))
    {
        const ssize_t got = read(file, buffer + size, sizeof(buffer) - size);
        if (got < 0 && errno == EINTR)
        {
            continue;
        }
        if (got < 0)
        {
            return false;
        }
        if (got == 0)
        {
            break;
        }
        size += static_cast<size_t>(got);
    }
    text->assign(buffer, size);
    return size <= kMaxOrderBytes;
}

// Takes "key=value\n" from the front of the text.
bool TakeLine(std::string* text, const char* key, std::string* value)
{
    const std::string start = std::string(key) + "=";
    const size_t end = text->find('\n');
    if (end == std::string::npos || text->compare(0, start.size(), start) != 0)
    {
        return false;
    }
    *value = text->substr(start.size(), end - start.size());
    text->erase(0, end + 1);
    return true;
}

bool ParseNumber(const std::string& text, int64_t* number)
{
    if (text.empty() || text.size() > 12 || (text.size() > 1 && text[0] == '0') ||
        text.find_first_not_of("0123456789") != std::string::npos)
    {
        return false;
    }
    *number = std::stoll(text);
    return true;
}

bool IsRunId(const std::string& text)
{
    const std::string alphanumeric = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789";
    return !text.empty() && text.size() <= 47 && alphanumeric.find(text[0]) != std::string::npos &&
           text.find_first_not_of(alphanumeric + "._-") == std::string::npos;
}

// Returns what is wrong, or null.
const char* Check(std::string text, int64_t nowS, const BuiltInPath& builtIn, Order* order)
{
    std::string format, createdS, warmupS, endS;
    if (!TakeLine(&text, "format", &format) || !TakeLine(&text, "run_id", &order->runId) ||
        !TakeLine(&text, "path", &order->path) || !TakeLine(&text, "path_sha256", &order->pathSha256) ||
        !TakeLine(&text, "created_s", &createdS) || !TakeLine(&text, "warmup_s", &warmupS) ||
        !TakeLine(&text, "end_s", &endS))
    {
        return "not the seven lines";
    }
    std::string fault;
    if (TakeLine(&text, "decoder_fault", &fault))
    {
        if (fault == "refuse_first_input")
        {
            order->decoderFault = DecoderFault::RefuseFirstInput;
        }
        else if (fault == "first_keyframe_without_parameters")
        {
            order->decoderFault = DecoderFault::FirstKeyframeWithoutParameters;
        }
        else
        {
            return "unknown decoder_fault";
        }
    }
    if (!text.empty())
    {
        return "not the seven lines";
    }
    if (format != "1")
    {
        return "unknown format";
    }
    if (!IsRunId(order->runId))
    {
        return "bad run_id";
    }
    if (!ParseNumber(createdS, &order->createdS) || !ParseNumber(warmupS, &order->warmupS) ||
        !ParseNumber(endS, &order->endS) || order->warmupS > kMaxWarmupS)
    {
        return "bad number";
    }
    if (order->path != "none" && (builtIn.name == nullptr || order->path != builtIn.name))
    {
        return "path not in this build";
    }
    if (order->pathSha256 != (order->path == "none" ? "none" : builtIn.sha256))
    {
        return "wrong path_sha256";
    }
    if (order->createdS > nowS)
    {
        return "created in the future";
    }
    if (nowS - order->createdS > kMaxAgeS)
    {
        return "too old";
    }
    if (order->endS <= order->createdS || order->endS - order->createdS > kMaxLengthS)
    {
        return "end not within 25 minutes";
    }
    if (order->endS <= nowS)
    {
        return "end has passed";
    }
    return nullptr;
}

} // namespace

OrderResult TakeOrder(const char* file, int64_t nowS, const BuiltInPath& builtIn, Order* order, std::string* reason)
{
    struct stat info = {};
    if (lstat(file, &info) != 0 && errno == ENOENT)
    {
        return OrderResult::None;
    }

    std::string text;
    const int opened = open(file, O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
    const bool readable = opened >= 0 && ReadFile(opened, &text);
    if (opened >= 0)
    {
        close(opened);
    }
    if (unlink(file) != 0 || lstat(file, &info) == 0 || errno != ENOENT)
    {
        *reason = "cannot be deleted";
        return OrderResult::Refused;
    }
    const char* problem = readable ? Check(std::move(text), nowS, builtIn, order) : "cannot be read, or too long";
    if (problem != nullptr)
    {
        *reason = problem;
        return OrderResult::Refused;
    }
    return OrderResult::Accepted;
}

} // namespace lab
