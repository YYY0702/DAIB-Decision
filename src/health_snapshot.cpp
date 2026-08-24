#include "daib_decision/health_snapshot.h"

#include <algorithm>
#include <cmath>

namespace daib_decision
{

IngestResult HealthSnapshot::ingest(const ModuleStatus &status)
{
  if (status.source == Source::UNKNOWN)
    return IngestResult::REJECTED_UNKNOWN_SOURCE;
  if (!std::isfinite(status.received_at_s) || status.received_at_s < 0.0 ||
      !std::isfinite(status.valid_for_s) || status.valid_for_s < 0.0)
    return IngestResult::REJECTED_INVALID_TIME;

  const auto iter = latest_.find(status.source);
  if (iter != latest_.end())
  {
    const ModuleStatus &previous = iter->second;
    if (status.session < previous.session)
      return IngestResult::REJECTED_OLD_SESSION;
    if (status.session == previous.session &&
        status.sequence <= previous.sequence)
      return IngestResult::REJECTED_DUPLICATE_OR_REORDERED;
  }
  latest_[status.source] = status;
  return IngestResult::ACCEPTED;
}

bool HealthSnapshot::get(Source source, ModuleStatus &status) const
{
  const auto iter = latest_.find(source);
  if (iter == latest_.end()) return false;
  status = iter->second;
  return true;
}

bool HealthSnapshot::fresh(Source source, double now_s,
                           double configured_timeout_s) const
{
  ModuleStatus status;
  if (!get(source, status) || !std::isfinite(now_s) || now_s < status.received_at_s)
    return false;
  double timeout = std::max(0.0, configured_timeout_s);
  if (status.valid_for_s > 0.0)
    timeout = timeout > 0.0 ? std::min(timeout, status.valid_for_s)
                            : status.valid_for_s;
  return timeout > 0.0 && now_s - status.received_at_s <= timeout;
}

void HealthSnapshot::clear(Source source)
{
  latest_.erase(source);
}

}  // namespace daib_decision
