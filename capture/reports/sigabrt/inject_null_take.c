/* LD_PRELOAD fault injector (sandbox only): makes the N-th successful rcl_take_serialized_message() look like a
 * "valid sample with zero-length payload", i.e. exactly what rmw_fastrtps_shared_cpp::_take_serialized_message
 * hands to rclcpp when the DDS sample has an empty payload and the freshly created SerializedMessage(0) was never
 * resized (buffer==NULL, capacity==0, length==0, taken==true).
 *   SHIM_AT_TAKE=29  inject on the 29th taken sample (global counter over all subscriptions)
 *   SHIM_TOPIC=xxx   only count samples whose topic contains xxx (default: all)
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <rcl/subscription.h>
#include <rcl/types.h>
#include <rmw/types.h>
typedef rcl_ret_t (*take_fn)(const rcl_subscription_t *, rmw_serialized_message_t *, rmw_message_info_t *, rmw_subscription_allocation_t *);
static volatile long counter = 0;
rcl_ret_t rcl_take_serialized_message(const rcl_subscription_t * sub, rmw_serialized_message_t * msg,
  rmw_message_info_t * info, rmw_subscription_allocation_t * alloc)
{
  static take_fn real = NULL;
  if (!real) { real = (take_fn)dlsym(RTLD_NEXT, "rcl_take_serialized_message");
    if (!real) { void *h = dlopen("librcl.so", RTLD_NOW | RTLD_NOLOAD); if (!h) h = dlopen("librcl.so", RTLD_NOW); real = (take_fn)dlsym(h, "rcl_take_serialized_message"); }
    if (!real) { fprintf(stderr, "[inject] cannot resolve real symbol\n"); abort(); } }
  rcl_ret_t r = real(sub, msg, info, alloc);
  if (r != RCL_RET_OK) return r;     /* RCL_RET_SUBSCRIPTION_TAKE_FAILED etc. pass through */
  const char * at = getenv("SHIM_AT_TAKE"); if (!at) return r;
  const char * want = getenv("SHIM_TOPIC");
  const char * tn = rcl_subscription_get_topic_name(sub);
  if (want && (!tn || !strstr(tn, want))) return r;
  long n = __sync_add_and_fetch(&counter, 1);
  if (n == atol(at)) {
    fprintf(stderr, "[inject] take #%ld topic=%s: replacing payload (len=%zu) by NULL/0-length buffer\n", n, tn, msg->buffer_length);
    if (msg->buffer) { msg->allocator.deallocate(msg->buffer, msg->allocator.state); }
    msg->buffer = NULL; msg->buffer_capacity = 0; msg->buffer_length = 0;
  }
  return r;
}
