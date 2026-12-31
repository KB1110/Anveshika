// The order of the mission's modes, and what follows when one of them fails.
#ifndef ANVESHIKA_MISSION__MISSION_HPP_
#define ANVESHIKA_MISSION__MISSION_HPP_

namespace anveshika_mission
{

enum class Mode
{
  GO_TO_SAMPLE_SITE,
  SEARCH_SAMPLE,
  GO_TO_SAMPLE,
  PICK,
  GO_TO_CONTAINER_SITE,
  SEARCH_CONTAINER,
  GO_TO_CONTAINER,
  DROP,
  GO_TO_EXIT,
  FINISHED,
};

const char * name(Mode mode);

/// Each round fetches one sample and drops it into the container. After the last one the rover
/// drives to the exit.
class Mission
{
public:
  /// tries: how often to look for the same sample or container before giving up on it.
  Mission(int rounds, int tries);

  Mode mode() const {return mode_;}
  int round() const {return round_;}  // from 0
  int dropped() const {return dropped_;}

  /// The current mode has ended: change to the next one.
  void next(bool success);

private:
  void next_round();
  void retry(Mode mode, bool give_up_round);

  const int rounds_, max_tries_;
  Mode mode_ = Mode::GO_TO_SAMPLE_SITE;
  int round_ = 0;
  int tries_ = 1;
  int dropped_ = 0;
};

}  // namespace anveshika_mission

#endif  // ANVESHIKA_MISSION__MISSION_HPP_
