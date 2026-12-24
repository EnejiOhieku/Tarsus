#include "ros_node.h"
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <zenoh-pico.h>
#include "tarsus/tc_ros_types.h"

#define PUBLISHERS 4
#define SERVICES 8
#define KEY 256
#define REQUEST 2048
#define RESPONSE 4096

struct attachment { int64_t sequence, time_ns; uint8_t gid_size, gid[16]; } __attribute__((packed));     /* rmw_zenoh's */

struct publisher { z_owned_publisher_t pub; struct attachment tag; pthread_mutex_t lock; };
struct service { z_owned_queryable_t q; ros_service_fn fn; void *arg; };

static struct {
    bool open;
    int socket, publishers, services, tokens;
    z_owned_session_t session;
    struct publisher pub[PUBLISHERS];
    struct service srv[SERVICES];
    z_owned_liveliness_token_t token[1 + PUBLISHERS + SERVICES];
    char zid[33], node[32];
    int domain;
} n;
static uint8_t request[REQUEST], response[RESPONSE];        /* requests arrive one at a time */

static int64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

/* Tells the ROS graph that something exists. entity is unique within the node. */
static bool announce(const char *kind, int entity, const char *name, const char *type, const char *depth)
{
    char key[KEY * 2], mangled[64];
    if (name) {
        snprintf(mangled, sizeof mangled, "%s", name);
        for (char *c = mangled; *c; c++) if (*c == '/') *c = '%';
        snprintf(key, sizeof key, "@ros2_lv/%d/%s/0/%d/%s/%%/%%/%s/%%%s/%s/%s/::,%s:,:,:,,", n.domain, n.zid, entity, kind, n.node, mangled, type, tc_ros_type_hash(type), depth);
    } else {
        snprintf(key, sizeof key, "@ros2_lv/%d/%s/0/0/NN/%%/%%/%s", n.domain, n.zid, n.node);
    }
    z_view_keyexpr_t k;
    if (z_view_keyexpr_from_str(&k, key) != Z_OK) return false;
    if (z_liveliness_declare_token(z_loan(n.session), &n.token[n.tokens], z_loan(k), NULL) != Z_OK) return false;
    n.tokens++;
    return true;
}

bool ros_open(const char *locator, int domain, const char *node)
{
    z_owned_config_t c;
    memset(&n, 0, sizeof n);
    z_config_default(&c);
    zp_config_insert(z_loan_mut(c), Z_CONFIG_MODE_KEY, "client");
    if (locator[0]) zp_config_insert(z_loan_mut(c), Z_CONFIG_CONNECT_KEY, locator);
    if (z_open(&n.session, z_move(c), NULL) != Z_OK) return false;
    n.open = true;
    n.domain = domain;
    snprintf(n.node, sizeof n.node, "%s", node);
    z_id_t id = z_info_zid(z_loan(n.session));
    for (int i = 0; i < 16; i++) snprintf(n.zid + 2 * i, 3, "%02x", id.id[i]);
    /* zenoh-pico does not report a connection closed by the router until the router's lease ends (60 s for ROS 2),
     * so ros_alive looks at the socket itself. */
    n.socket = -1;
    _z_transport_t *t = &_Z_RC_IN_VAL(z_loan(n.session))->_tp;
    if (t->_type == _Z_TRANSPORT_UNICAST_TYPE && t->_transport._unicast._peers)
        n.socket = _z_transport_peer_unicast_slist_value(t->_transport._unicast._peers)->_socket._fd;
    if (announce(NULL, 0, NULL, NULL, NULL)) return true;
    ros_close();
    return false;
}

bool ros_alive(void)
{
    if (!n.open || z_session_is_closed(z_loan(n.session))) return false;
    if (n.socket < 0) return true;
    char c;
    ssize_t r = recv(n.socket, &c, 1, MSG_PEEK | MSG_DONTWAIT);
    return r > 0 || (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR));
}

void ros_close(void)
{
    if (!n.open) return;
    n.open = false;
    for (int i = 0; i < n.publishers; i++) {
        pthread_mutex_lock(&n.pub[i].lock);         /* wait for a send in progress */
        z_drop(z_move(n.pub[i].pub));
        pthread_mutex_unlock(&n.pub[i].lock);
    }
    for (int i = 0; i < n.services; i++) z_drop(z_move(n.srv[i].q));
    for (int i = 0; i < n.tokens; i++) z_drop(z_move(n.token[i]));
    z_drop(z_move(n.session));
}

static bool key_for(z_view_keyexpr_t *k, char buf[KEY], const char *name, const char *type)
{
    const char *hash = tc_ros_type_hash(type);
    return hash && snprintf(buf, KEY, "%d/%s/%s/%s", n.domain, name, type, hash) < KEY && z_view_keyexpr_from_str(k, buf) == Z_OK;
}

int ros_advertise(const char *topic, const char *type)
{
    char buf[KEY];
    z_view_keyexpr_t k;
    struct publisher *p = &n.pub[n.publishers];
    if (n.publishers == PUBLISHERS || !key_for(&k, buf, topic, type)) return -1;
    z_publisher_options_t o;
    z_publisher_options_default(&o);
    o.congestion_control = Z_CONGESTION_CONTROL_DROP;
    if (z_declare_publisher(z_loan(n.session), &p->pub, z_loan(k), &o) != Z_OK) return -1;
    p->tag = (struct attachment){.gid_size = 16};
    z_id_t id = z_info_zid(z_loan(n.session));
    memcpy(p->tag.gid, id.id, 16);
    p->tag.gid[15] ^= (uint8_t)(n.publishers + 1);
    pthread_mutex_init(&p->lock, NULL);
    int me = n.publishers++;
    return announce("MP", 10 + me, topic, type, "1") ? me : -1;
}

/* One message at a time over the shared connection: zenoh-pico drops a message, saying nothing, when another one is being sent. */
static pthread_mutex_t sending = PTHREAD_MUTEX_INITIALIZER;

bool ros_publish(int me, const uint8_t *head, size_t head_size, const uint8_t *body, size_t body_size)
{
    if (me < 0 || !n.open) return false;
    struct publisher *p = &n.pub[me];
    pthread_mutex_lock(&p->lock);
    bool ok = false;
    if (n.open) {
        z_owned_bytes_t part, message, tag;
        z_owned_bytes_writer_t w;
        z_bytes_writer_empty(&w);
        z_bytes_from_static_buf(&part, head, head_size);
        z_bytes_writer_append(z_loan_mut(w), z_move(part));
        if (body_size) {
            z_bytes_from_static_buf(&part, body, body_size);
            z_bytes_writer_append(z_loan_mut(w), z_move(part));
        }
        z_bytes_writer_finish(z_move(w), &message);
        p->tag.sequence++;
        p->tag.time_ns = now_ns();
        z_bytes_copy_from_buf(&tag, (const uint8_t *)&p->tag, sizeof p->tag);
        z_publisher_put_options_t o;
        z_publisher_put_options_default(&o);
        o.attachment = z_move(tag);
        pthread_mutex_lock(&sending);
        ok = z_publisher_put(z_loan(p->pub), z_move(message), &o) == Z_OK;
        pthread_mutex_unlock(&sending);
    }
    pthread_mutex_unlock(&p->lock);
    return ok;
}

static void on_query(z_loaned_query_t *q, void *arg)
{
    struct service *s = arg;
    struct attachment tag;
    const z_loaned_bytes_t *payload = z_query_payload(q), *sent = z_query_attachment(q);
    size_t len = payload ? z_bytes_len(payload) : 0;
    if (!len || len > sizeof request || !sent || z_bytes_len(sent) != sizeof tag) return;
    z_bytes_reader_t r = z_bytes_get_reader(payload);
    z_bytes_reader_read(&r, request, len);
    r = z_bytes_get_reader(sent);
    z_bytes_reader_read(&r, (uint8_t *)&tag, sizeof tag);
    size_t size = s->fn(request, len, response, sizeof response, s->arg);
    if (!size) return;
    tag.time_ns = now_ns();     /* the client's sequence number and id go back */
    z_owned_bytes_t body, back;
    z_bytes_copy_from_buf(&body, response, size);
    z_bytes_copy_from_buf(&back, (const uint8_t *)&tag, sizeof tag);
    z_query_reply_options_t o;
    z_query_reply_options_default(&o);
    o.attachment = z_move(back);
    z_query_reply(q, z_query_keyexpr(q), z_move(body), &o);
}

bool ros_serve(const char *service, const char *type, ros_service_fn fn, void *arg)
{
    char buf[KEY];
    z_view_keyexpr_t k;
    struct service *s = &n.srv[n.services];
    if (n.services == SERVICES || !key_for(&k, buf, service, type)) return false;
    s->fn = fn; s->arg = arg;
    z_owned_closure_query_t c;
    z_closure(&c, on_query, NULL, s);
    z_queryable_options_t o;
    z_queryable_options_default(&o);
    o.complete = true;
    if (z_declare_queryable(z_loan(n.session), &s->q, z_loan(k), z_move(c), &o) != Z_OK) return false;
    n.services++;
    return announce("SS", 100 + n.services, service, type, "10");
}
