#include "anveshika_mission/mission.hpp"

namespace anveshika_mission
{

const char * name(Mode mode)
{
  switch (mode) {
    case Mode::GO_TO_SAMPLE_SITE: return "going to the sample site";
    case Mode::SEARCH_SAMPLE: return "searching for a sample";
    case Mode::GO_TO_SAMPLE: return "going to the sample";
    case Mode::PICK: return "picking up the sample";
    case Mode::GO_TO_CONTAINER_SITE: return "going to the container site";
    case Mode::SEARCH_CONTAINER: return "searching for the container";
    case Mode::GO_TO_CONTAINER: return "going to the container";
    case Mode::DROP: return "dropping the sample";
    case Mode::GO_TO_EXIT: return "going to the exit";
    case Mode::FINISHED: return "finished";
  }
  return "";
}

Mission::Mission(int rounds, int tries)
: rounds_(rounds), max_tries_(tries)
{
  if (rounds_ <= 0) {
    mode_ = Mode::GO_TO_EXIT;
  }
}

void Mission::next(bool success)
{
  switch (mode_) {
    // Search from wherever the rover got to
    case Mode::GO_TO_SAMPLE_SITE:
      mode_ = Mode::SEARCH_SAMPLE;
      break;
    case Mode::GO_TO_CONTAINER_SITE:
      mode_ = Mode::SEARCH_CONTAINER;
      break;

    case Mode::SEARCH_SAMPLE:
      if (success) {
        mode_ = Mode::GO_TO_SAMPLE;
      } else {
        next_round();
      }
      break;
    case Mode::GO_TO_SAMPLE:
      if (success) {
        mode_ = Mode::PICK;
      } else {
        retry(Mode::SEARCH_SAMPLE, true);
      }
      break;
    case Mode::PICK:
      if (success) {
        mode_ = Mode::GO_TO_CONTAINER_SITE;
        tries_ = 1;
      } else {
        retry(Mode::SEARCH_SAMPLE, true);
      }
      break;

    // The claw is full, so without the container there is nothing left to do but leave
    case Mode::SEARCH_CONTAINER:
      mode_ = success ? Mode::GO_TO_CONTAINER : Mode::GO_TO_EXIT;
      break;
    case Mode::GO_TO_CONTAINER:
      if (success) {
        mode_ = Mode::DROP;
      } else {
        retry(Mode::SEARCH_CONTAINER, false);
      }
      break;
    case Mode::DROP:
      if (success) {
        ++dropped_;
        next_round();
      } else {
        retry(Mode::SEARCH_CONTAINER, false);
      }
      break;

    case Mode::GO_TO_EXIT:
    case Mode::FINISHED:
      mode_ = Mode::FINISHED;
      break;
  }
}

void Mission::next_round()
{
  tries_ = 1;
  mode_ = ++round_ < rounds_ ? Mode::GO_TO_SAMPLE_SITE : Mode::GO_TO_EXIT;
}

void Mission::retry(Mode mode, bool give_up_round)
{
  if (tries_ < max_tries_) {
    ++tries_;
    mode_ = mode;
  } else if (give_up_round) {
    next_round();
  } else {
    mode_ = Mode::GO_TO_EXIT;
  }
}

}  // namespace anveshika_mission
