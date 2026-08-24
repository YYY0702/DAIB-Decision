#pragma once

#include <map>

#include "daib_decision/types.h"

namespace daib_decision
{

enum class IngestResult
{
  ACCEPTED,
  REJECTED_UNKNOWN_SOURCE,
  REJECTED_OLD_SESSION,
  REJECTED_DUPLICATE_OR_REORDERED,
  REJECTED_INVALID_TIME
};

class HealthSnapshot
{
public:
  IngestResult ingest(const ModuleStatus &status);
  bool get(Source source, ModuleStatus &status) const;
  bool fresh(Source source, double now_s, double configured_timeout_s) const;
  void clear(Source source);

private:
  std::map<Source, ModuleStatus> latest_;
};

}  // namespace daib_decision
