#pragma once
#include <Arduino.h>
#include <string.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/float32_multi_array.h>
#include "config.h"

/*
 * Node: classe abstrata de no micro-ROS. Todos os topicos usam std_msgs/Float32MultiArray (sem
 * layout), o que permite testar com `ros2 topic pub/echo` e evita mensagens customizadas.
 *
 *   subscribe(spec)  registra uma inscricao (topico + callback com os floats recebidos)
 *   publish(spec)    publica um vetor de floats num topico ja declarado (addPublisher)
 *
 * As entidades rcl so existem enquanto ha sessao com o agent: o Manager chama create() ao
 * conectar e destroy() ao perder o agent; o registro de topicos (setupTopics) e feito uma vez.
 * Cada subclasse implementa setupTopics() declarando seus publicadores e inscricoes.
 */
typedef void (*FloatsCallback)(const float *values, size_t count, void *ctx);

struct SubscribeSpec { const char *topic; FloatsCallback callback; void *context; };
struct PublishSpec   { const char *topic; const float *values; size_t count; };

class Node {
 public:
  enum { MAX_PUBS = 2, MAX_SUBS = 2, MAX_FLOATS = 8, TOPIC_LEN = 48, NAME_LEN = 32 };

  explicit Node(const char *name) {
    strlcpy(name_, name, sizeof(name_));
    memset(pubs_, 0, sizeof(pubs_));
    memset(subs_, 0, sizeof(subs_));
  }
  virtual ~Node() {}

  virtual void setupTopics() = 0;             // declara publicadores e inscricoes (abstrata)

  // ---- registro (antes de conectar) ----
  bool addPublisher(const char *topic) {
    for (int i = 0; i < MAX_PUBS; i++) {
      if (!pubs_[i].used) { strlcpy(pubs_[i].topic, topic, TOPIC_LEN); pubs_[i].used = true; return true; }
    }
    return false;
  }

  bool subscribe(const SubscribeSpec &spec) {
    for (int i = 0; i < MAX_SUBS; i++) {
      if (!subs_[i].used) {
        strlcpy(subs_[i].topic, spec.topic, TOPIC_LEN);
        subs_[i].cb = spec.callback;
        subs_[i].ctx = spec.context;
        subs_[i].used = true;
        return true;
      }
    }
    return false;
  }
  bool subscribe(const char *topic, FloatsCallback cb, void *ctx = nullptr) {
    SubscribeSpec s = { topic, cb, ctx };
    return subscribe(s);
  }

  // ---- publicacao (so com sessao ativa) ----
  bool publish(const PublishSpec &spec) {
    for (int i = 0; i < MAX_PUBS; i++) {
      PubEntry &e = pubs_[i];
      if (!e.used || !e.created || strcmp(e.topic, spec.topic) != 0) continue;
      size_t n = spec.count > (size_t)MAX_FLOATS ? (size_t)MAX_FLOATS : spec.count;
      memcpy(e.buf, spec.values, n * sizeof(float));
      e.msg.data.size = n;
      return rcl_publish(&e.pub, &e.msg, NULL) == RCL_RET_OK;
    }
    return false;
  }
  bool publish(const char *topic, const float *values, size_t count) {
    PublishSpec s = { topic, values, count };
    return publish(s);
  }

  // ---- ciclo de vida das entidades rcl (chamado pelo Manager) ----
  // fallbackNode: se o agent/biblioteca nao aceitar um segundo no, reutiliza este.
  bool create(rclc_support_t *support, rcl_node_t *fallbackNode = nullptr) {
    ownNode_ = rcl_get_zero_initialized_node();
    rcl_ret_t rc = rclc_node_init_default(&ownNode_, name_, "", support);
    if (rc == RCL_RET_OK) {
      node_ = &ownNode_;
      ownsNode_ = true;
    } else if (fallbackNode) {
      rcl_reset_error();
      node_ = fallbackNode;
      ownsNode_ = false;
    } else {
      return false;
    }

    for (int i = 0; i < MAX_PUBS; i++) {
      PubEntry &e = pubs_[i];
      if (!e.used) continue;
      e.pub = rcl_get_zero_initialized_publisher();
      memset(&e.msg, 0, sizeof(e.msg));
      e.msg.data.data = e.buf;
      e.msg.data.size = 0;
      e.msg.data.capacity = MAX_FLOATS;
      if (rclc_publisher_init_best_effort(&e.pub, node_,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), e.topic) != RCL_RET_OK) return false;
      e.created = true;
    }
    for (int i = 0; i < MAX_SUBS; i++) {
      SubEntry &e = subs_[i];
      if (!e.used) continue;
      e.sub = rcl_get_zero_initialized_subscription();
      memset(&e.msg, 0, sizeof(e.msg));
      e.msg.data.data = e.buf;
      e.msg.data.size = 0;
      e.msg.data.capacity = MAX_FLOATS;
      if (rclc_subscription_init_default(&e.sub, node_,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), e.topic) != RCL_RET_OK) return false;
      e.created = true;
    }
    return true;
  }

  bool addToExecutor(rclc_executor_t *exec) {
    for (int i = 0; i < MAX_SUBS; i++) {
      SubEntry &e = subs_[i];
      if (!e.used || !e.created) continue;
      if (rclc_executor_add_subscription_with_context(exec, &e.sub, &e.msg, &Node::subTrampoline, &e, ON_NEW_DATA) != RCL_RET_OK) return false;
    }
    return true;
  }

  void destroy() {
    if (!node_) return;
    for (int i = 0; i < MAX_PUBS; i++) {
      if (pubs_[i].created) { rcl_publisher_fini(&pubs_[i].pub, node_); pubs_[i].created = false; }
    }
    for (int i = 0; i < MAX_SUBS; i++) {
      if (subs_[i].created) { rcl_subscription_fini(&subs_[i].sub, node_); subs_[i].created = false; }
    }
    if (ownsNode_) rcl_node_fini(&ownNode_);
    node_ = nullptr;
    ownsNode_ = false;
  }

  rcl_node_t *rclNode() { return node_; }
  bool isSharingNode() const { return node_ != nullptr && !ownsNode_; }
  const char *name() const { return name_; }

 private:
  struct PubEntry {
    char topic[TOPIC_LEN];
    rcl_publisher_t pub;
    std_msgs__msg__Float32MultiArray msg;
    float buf[MAX_FLOATS];
    bool used;
    bool created;
  };
  struct SubEntry {
    char topic[TOPIC_LEN];
    rcl_subscription_t sub;
    std_msgs__msg__Float32MultiArray msg;
    float buf[MAX_FLOATS];
    FloatsCallback cb;
    void *ctx;
    bool used;
    bool created;
  };

  static void subTrampoline(const void *msgin, void *context) {
    SubEntry *e = (SubEntry *)context;
    const std_msgs__msg__Float32MultiArray *m = (const std_msgs__msg__Float32MultiArray *)msgin;
    if (e && e->cb && m) e->cb(m->data.data, m->data.size, e->ctx);
  }

  char name_[NAME_LEN];
  rcl_node_t ownNode_;
  rcl_node_t *node_ = nullptr;
  bool ownsNode_ = false;
  PubEntry pubs_[MAX_PUBS];
  SubEntry subs_[MAX_SUBS];
};
