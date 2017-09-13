#pragma once

#include <srrg_messages/message_reader.h>
#include <srrg_messages/message_timestamp_synchronizer.h>
#include <srrg_messages/pinhole_image_message.h>

#include <string>
#include <vector>

namespace sc = srrg_core;

class ImageMsgPair {
 public:
  ImageMsgPair() = default;
  ImageMsgPair(sc::PinholeImageMessage* depth_msg,
               sc::BaseImageMessage* rgb_msg)
      : _depth_msg{depth_msg}, _rgb_msg{rgb_msg} {
    if (_depth_msg && _rgb_msg) { _valid = true; }
  }
  inline bool valid() const { return _valid; }
  inline sc::PinholeImageMessage* depth_msg() const { return _depth_msg; }
  inline sc::BaseImageMessage* rgb_msg() const { return _rgb_msg; }

 private:
  sc::PinholeImageMessage* _depth_msg = nullptr;
  sc::BaseImageMessage* _rgb_msg = nullptr;
  bool _valid = false;
};

class ImageLoader {
 public:
  ImageLoader(const std::string& filename,
              const std::vector<std::string>& depth_topics,
              const std::vector<std::string>& rgb_topics)
      : _synchronizers{depth_topics.size()} {
    _reader.open(filename);

    // initialize synchronizers
    if (rgb_topics.size() > 0) {
      for (size_t i = 0; i < depth_topics.size(); i++) {
        std::vector<std::string> depth_plus_rgb_topic;
        depth_plus_rgb_topic.push_back(depth_topics[i]);
        depth_plus_rgb_topic.push_back(rgb_topics[i]);
        _synchronizers[i].setTopics(depth_plus_rgb_topic);
        _synchronizers[i].setTimeInterval(0.03);
      }
    }
  }

  ImageMsgPair GetNextImagePair() {
    while (_reader.good()) {
      srrg_core::BaseMessage* msg = _reader.readMessage();
      if (!msg) { continue; }
      srrg_core::BaseImageMessage* base_img =
          dynamic_cast<srrg_core::BaseImageMessage*>(msg);
      if (!base_img) {
        delete msg;
        continue;
      }

      srrg_core::BaseImageMessage* base_depth_img = nullptr;
      srrg_core::BaseImageMessage* base_rgb_img = nullptr;
      auto& synchronizer = _synchronizers.front();
      synchronizer.putMessage(base_img);
      if (!synchronizer.messagesReady()) { continue; }
      base_depth_img = dynamic_cast<srrg_core::BaseImageMessage*>(
          synchronizer.messages()[0].get());
      base_rgb_img = dynamic_cast<srrg_core::BaseImageMessage*>(
          synchronizer.messages()[1].get());
      srrg_core::PinholeImageMessage* depth_img =
          dynamic_cast<srrg_core::PinholeImageMessage*>(base_depth_img);
      if (!depth_img || !base_rgb_img) { continue; }
      return ImageMsgPair(depth_img, base_rgb_img);
    }
    fprintf(stderr, "ERROR! No image pair present in reader!\n");
    return ImageMsgPair(nullptr, nullptr);
  }

  void Reset() {
    _synchronizers.front().reset();
  }

 private:
  srrg_core::MessageReader _reader;
  std::vector<srrg_core::MessageTimestampSynchronizer> _synchronizers;
};
