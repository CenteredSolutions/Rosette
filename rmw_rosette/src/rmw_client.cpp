// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file rmw_client.cpp
 * @brief rmw_create_client / rmw_send_request / rmw_take_response.
 *
 * A client is a writer on the request topic and a reader on the reply topic
 * (service_endpoints.hpp). Each request carries PID_RELATED_SAMPLE_IDENTITY
 * naming this client's reply reader, the convention rmw_fastrtps_cpp servers
 * expect. Every server reply goes to every client of the service, and this
 * client keeps only the replies to its own requests. A server speaks one of
 * two dialects (compat/cyclone_request_header.hpp), chosen by its vendor:
 *
 * | Server vendor       | Request adds                      | A reply is this client's when  |
 * |---------------------|-----------------------------------|--------------------------------|
 * | Eclipse Cyclone DDS | header {request_writer_key(), SN} | its header names that key      |
 * | any other (DDS-RPC) | nothing more                      | its related sample identity    |
 * |                     |                                   | names the request writer or    |
 * |                     |                                   | the reply reader               |
 *
 * Either way the reply reports the request's sequence number, which
 * rmw_send_request() returned as its sequence id, so rcl can pair reply
 * with request.
 */

#include "rmw_rosette/argument_checks.hpp"
#include "rmw_rosette/compat/cyclone_request_header.hpp"
#include "rmw_rosette/compat/service_dialect.hpp"
#include "rmw_rosette/guid.hpp"
#include "rmw_rosette/identifier.h"
#include "rmw_rosette/message_codec.hpp"
#include "rmw_rosette/pool.hpp"
#include "rmw_rosette/qos.hpp"
#include "rmw_rosette/ros_features.h"
#include "rmw_rosette/serialize_for_write.hpp"
#include "rmw_rosette/service_endpoints.hpp"
#include "rmw_rosette/types.hpp"

#include <rmw/error_handling.h>
#include <rmw/rmw.h>

#include <cstring>

namespace rtps = rosette::rtps;

namespace {

struct ClientSlot {
    rmw_client_t handle{};
    rmw_rosette::Client impl{};
};

rmw_rosette::Pool<ClientSlot, rmw_rosette::kClientCapacity>& client_pool() {
    static rmw_rosette::Pool<ClientSlot, rmw_rosette::kClientCapacity> pool;
    return pool;
}

/// `rmw_client_t` is the first member of `ClientSlot` (standard layout).
ClientSlot* slot_from(rmw_client_t* client) noexcept {
    return reinterpret_cast<ClientSlot*>(client);
}

/// Reply-reader callback: buffers only replies correlated with this client,
/// so rmw_wait() wakes only for this client's replies. A DDS-RPC server names
/// the request either by the request writer's GUID or, when the request
/// carried one, by the client's reply-reader GUID (rmw_fastrtps_cpp servers
/// do the latter), so both identify this client. The dialect is buffered with
/// the reply, because the server's participant may leave before
/// rmw_take_response(), and then its vendor is no longer known.
void on_reply(const rtps::CacheChange& change, void* user_data) noexcept {
    auto* impl = static_cast<rmw_rosette::Client*>(user_data);
    if (!impl->request_writer || !impl->reply_reader) {
        return;
    }

    const rmw_rosette::ServiceDialect dialect = rmw_rosette::service_dialect_of(
        *impl->node->context->participant, change.writerGuid.prefix);
    if (dialect == rmw_rosette::ServiceDialect::Cyclone) {
        rmw_rosette::CycloneRequestHeader header{};
        if (change.inlineQos.hasRelatedSampleIdentity
            || !rmw_rosette::read_cyclone_request_header(change.payload.data, change.payload.size,
                                                         header)
            || header.client_id != rmw_rosette::request_writer_key(impl->request_writer->guid())) {
            return;
        }
    } else {
        const rtps::Guid& target = change.inlineQos.relatedSampleIdentity.writerGuid;
        if (!change.inlineQos.hasRelatedSampleIdentity
            || (target != impl->request_writer->guid() && target != impl->reply_reader->guid())) {
            return;
        }
    }

    impl->replies.push(change, dialect);
}

/// The dialect of the servers the request writer has matched: Cyclone when
/// any matched request reader is Cyclone's, DDS-RPC otherwise (and with none).
/// The caller holds the context lock.
rmw_rosette::ServiceDialect matched_server_dialect(
    const rmw_rosette::Client& impl, const rtps::RTPSParticipant& participant) noexcept {
    const bool any_cyclone =
        impl.request_writer->any_matched_reader([&participant](const rtps::Guid& reader) {
            return rmw_rosette::service_dialect_of(participant, reader.prefix)
                   == rmw_rosette::ServiceDialect::Cyclone;
        });
    return any_cyclone ? rmw_rosette::ServiceDialect::Cyclone : rmw_rosette::ServiceDialect::DdsRpc;
}

/// How write_request() ended.
enum class RequestWrite { Written, DialectChanged, Failed };

/**
 * @brief Writes an encoded request, unless the matched servers' dialect is
 *   no longer the one it was encoded for.
 *
 * Takes the context lock, which also keeps the writer's next sequence number
 * for this write, so the Cyclone header's sequence is the DATA's.
 *
 * @param[in,out] dialect In: the dialect `payload` was encoded for. Out, on
 *   `DialectChanged`: the dialect the matched servers speak now.
 * @return `DialectChanged` when a server matched or left while the request
 *   was encoded, and `payload` is left unwritten for the caller to drop.
 */
RequestWrite write_request(rmw_rosette::Context& ctx, rmw_rosette::Client& impl,
                           rtps::BufRef& payload, rmw_rosette::ServiceDialect& dialect,
                           rtps::SequenceNumber& sn) {
    rmw_rosette::ContextUpdateLock    lock(ctx);
    const rmw_rosette::ServiceDialect matched = matched_server_dialect(impl, *ctx.participant);
    if (matched != dialect) {
        dialect = matched;
        return RequestWrite::DialectChanged;
    }

    if (dialect == rmw_rosette::ServiceDialect::Cyclone) {
        rmw_rosette::write_cyclone_request_header(
            {rmw_rosette::request_writer_key(impl.request_writer->guid()),
             impl.request_writer->next_sequence_number().to_int64()},
            payload.data);
    }

    // Name this client's reply reader, as rmw_fastrtps_cpp clients do; the
    // sequence number is unknown until the writer assigns it.
    rtps::InlineQos qos{};
    qos.hasRelatedSampleIdentity = true;
    qos.relatedSampleIdentity.writerGuid = impl.reply_reader->guid();
    qos.relatedSampleIdentity.sequenceNumber = rtps::SEQUENCENUMBER_UNKNOWN;
    return impl.request_writer->write_async_owned(rtps::ChangeKind::ALIVE,
                                                  static_cast<rtps::BufRef&&>(payload), qos, &sn)
               ? RequestWrite::Written
               : RequestWrite::Failed;
}

}  // namespace

extern "C" {

/**
 * @brief Creates a service client backed by a request writer and a reply reader.
 *
 * @param[in] node         Node the client belongs to.
 * @param[in] type_support Service type support from rosidl-generated code.
 * @param[in] service_name Fully-qualified service name, as rcl passes it.
 * @param[in] qos_policies QoS for both endpoints.
 * @return The new client, or `nullptr` when check_endpoint_arguments()
 *   refuses an argument, the type
 *   resolves to no codec, the client pool (kClientCapacity) is exhausted,
 *   or the participant tables are full.
 *
 * Verification:
 * - Correct means: calls to a stock rclpy/rclcpp service on
 *   rmw_fastrtps_cpp return that service's replies.
 * - Covered by: tests/ros2 service interop.
 *
 * References:
 * - rmw/rmw.h (Humble), `rmw_create_client`
 */
rmw_client_t* rmw_create_client(const rmw_node_t* node,
                                const rosidl_service_type_support_t* type_support,
                                const char* service_name,
                                const rmw_qos_profile_t* qos_policies) {
    if (rmw_rosette::check_endpoint_arguments(node, type_support, service_name, qos_policies,
                                              __func__)
        != RMW_RET_OK) {
        return nullptr;
    }

    auto* node_impl = static_cast<rmw_rosette::Node*>(node->data);
    rmw_rosette::ContextUpdateLock lock(*node_impl->context);

    ClientSlot* slot = client_pool().acquire();
    if (!slot) {
        RMW_SET_ERROR_MSG("rmw_rosette: rmw_create_client: client pool exhausted "
                          "(RMW_ROSETTE_MAX_CLIENTS)");
        return nullptr;
    }
    rmw_rosette::Client& impl = slot->impl;
    if (!rmw_rosette::resolve_service_codecs(type_support, impl.request_codec,
                                             impl.response_codec)) {
        RMW_SET_ERROR_MSG("rmw_rosette: rmw_create_client: unsupported type support");
        client_pool().release(slot);
        return nullptr;
    }
    const rmw_rosette::ServiceEndpointsStatus status = rmw_rosette::create_service_endpoints(
            *node_impl, rmw_rosette::ServiceRole::Client, service_name, *qos_policies,
            impl.request_codec, impl.response_codec, on_reply, &impl, impl.request_writer,
            impl.reply_reader);
    if (status != rmw_rosette::ServiceEndpointsStatus::Ok) {
        RMW_SET_ERROR_MSG(
            status == rmw_rosette::ServiceEndpointsStatus::NameTooLong
                ? "rmw_rosette: rmw_create_client: topic or type name longer than "
                  "RTPS_MAX_TOPIC_NAME_LEN - 1"
            : status == rmw_rosette::ServiceEndpointsStatus::TablesFull
                ? "rmw_rosette: rmw_create_client: participant endpoint tables full"
                : "rmw_rosette: rmw_create_client: cannot publish ros_discovery_info "
                  "(buffer pool exhausted)");
        client_pool().release(slot);
        return nullptr;
    }
    impl.node = node_impl;
    impl.qos = *qos_policies;
    impl.replies.set_depth(static_cast<uint32_t>(
        rmw_rosette::effective_qos(impl.qos, false, RMW_ROSETTE_MAX_PENDING_CHANGES).depth));
    std::strncpy(impl.service_name, service_name, sizeof(impl.service_name) - 1);

    slot->handle.implementation_identifier = rmw_rosette_identifier;
    slot->handle.data = &impl;
    slot->handle.service_name = impl.service_name;
    return &slot->handle;
}

/**
 * @brief Destroys a client, withdrawing both endpoints from discovery.
 *
 * @param[in] node The node the endpoint was created in; checked as a handle, not compared.
 * @param[in] client Client to destroy.
 * @return `RMW_RET_OK`, or `RMW_RET_INVALID_ARGUMENT` if `client` is null.
 *
 * References:
 * - rmw/rmw.h (Humble), `rmw_destroy_client`
 */
rmw_ret_t rmw_destroy_client(rmw_node_t* node, rmw_client_t* client) {
    const rmw_ret_t checked = rmw_rosette::check_node_and_handle(node, client, __func__, "client");
    if (checked != RMW_RET_OK) {
        return checked;
    }

    auto* impl = static_cast<rmw_rosette::Client*>(client->data);
    rmw_rosette::ContextUpdateLock lock(*impl->node->context);
    if (impl->node) {
        rmw_rosette::destroy_service_endpoints(*impl->node, impl->request_writer,
                                               impl->reply_reader);
    }
    client_pool().release(slot_from(client));
    return RMW_RET_OK;
}

/**
 * @brief Sends a request and returns the sequence id its reply will carry.
 *
 * @param[in]  client      Client sending the request.
 * @param[in]  ros_request Request message to encode.
 * @param[out] sequence_id The request DATA's sequence number; the matching
 *   reply's `request_id.sequence_number` equals it.
 * @return `RMW_RET_OK`; `RMW_RET_INVALID_ARGUMENT` for null arguments;
 *   `RMW_RET_ERROR` when encoding or the write fails, or when the matched
 *   servers' dialect changes during both of two encodings.
 *
 * When the matched server is a Cyclone DDS participant, the body starts
 * with the Cyclone request header {request_writer_key(), `*sequence_id`}
 * (compat/cyclone_request_header.hpp). The dialect is the one the matched
 * servers speak when the request is written; a request writer matched to
 * servers of both dialects, which ROS 2 does not support for one service,
 * uses the Cyclone one.
 *
 * Verification:
 * - Correct means: a stock rmw_fastrtps_cpp server replies with related
 *   sample identity {this client's request writer or reply reader GUID,
 *   `*sequence_id`}; a stock rmw_cyclonedds_cpp server replies with the
 *   header {request_writer_key(request writer GUID), `*sequence_id`}.
 * - Covered by: tests/ros2 service interop against both.
 *
 * References:
 * - rmw/rmw.h (Humble), `rmw_send_request`
 * - rmw_fastrtps_shared_cpp (Humble), rmw_request.cpp
 * - rmw_cyclonedds_cpp (Humble) rmw_node.cpp, rmw_send_request
 */
rmw_ret_t rmw_send_request(const rmw_client_t* client, const void* ros_request,
                           int64_t* sequence_id) {
    const rmw_ret_t checked = rmw_rosette::check_handle(
        client, __func__, "client", {{ros_request, "ros_request"}, {sequence_id, "sequence_id"}});
    if (checked != RMW_RET_OK) {
        return checked;
    }

    auto*                 impl = static_cast<rmw_rosette::Client*>(client->data);
    rmw_rosette::Context& ctx = *impl->node->context;

    // serialize_for_write() must run without the context lock, and the
    // participant can run while it waits for a pool block (or, on a host, on
    // the pump thread between the two locks), so a server can match or leave
    // between choosing the dialect and writing. write_request() checks again
    // and reports the current dialect, and the request is encoded once more.
    rmw_rosette::ServiceDialect dialect = rmw_rosette::ServiceDialect::DdsRpc;
    {
        rmw_rosette::ContextUpdateLock lock(ctx);
        dialect = matched_server_dialect(*impl, *ctx.participant);
    }

    rtps::SequenceNumber sn = rtps::SEQUENCENUMBER_UNKNOWN;
    RequestWrite         result = RequestWrite::DialectChanged;
    for (int attempt = 0; attempt < 2 && result == RequestWrite::DialectChanged; ++attempt) {
        rtps::BufRef payload = rmw_rosette::serialize_for_write(
            ctx, impl->request_codec, ros_request, impl->qos.reliability,
            rmw_rosette::service_header_size(dialect));
        if (!payload.valid()) {
            RMW_SET_ERROR_MSG("rmw_rosette: rmw_send_request: serialization failed");
            return RMW_RET_ERROR;
        }

        result = write_request(ctx, *impl, payload, dialect, sn);
    }

    if (result != RequestWrite::Written) {
        RMW_SET_ERROR_MSG(result == RequestWrite::Failed
                              ? "rmw_rosette: rmw_send_request: write failed"
                              : "rmw_rosette: rmw_send_request: matched servers kept changing");
        return RMW_RET_ERROR;
    }

    *sequence_id = sn.to_int64();
    return RMW_RET_OK;
}

/**
 * @brief Takes the oldest reply addressed to this client.
 *
 * @param[in]  client         Client to take from.
 * @param[out] request_header `request_id` of the request this replies to:
 *   the GUID the server correlated on (this client's request writer or reply
 *   reader; the request writer for a Cyclone server) and the sequence id
 *   rmw_send_request() returned.
 * @param[out] ros_response   Initialized response message to decode into.
 * @param[out] taken          `true` when a reply was taken.
 * @return `RMW_RET_OK` (including when nothing was waiting);
 *   `RMW_RET_INVALID_ARGUMENT` for null arguments; `RMW_RET_ERROR` when the
 *   reply fails to decode.
 *
 * References:
 * - rmw/rmw.h (Humble), `rmw_take_response`
 */
rmw_ret_t rmw_take_response(const rmw_client_t* client, rmw_service_info_t* request_header,
                            void* ros_response, bool* taken) {
    const rmw_ret_t checked = rmw_rosette::check_handle(
        client, __func__, "client",
        {{request_header, "request_header"}, {ros_response, "ros_response"}, {taken, "taken"}});
    if (checked != RMW_RET_OK) {
        return checked;
    }

    *taken = false;
    auto* impl = static_cast<rmw_rosette::Client*>(client->data);
    rmw_rosette::ContextLock lock(*impl->node->context);
    rmw_rosette::PendingChange change;
    if (!impl->replies.pop(change)) {
        return RMW_RET_OK;
    }

    const bool from_cyclone = change.dialect == rmw_rosette::ServiceDialect::Cyclone;
    rmw_rosette::CycloneRequestHeader cyclone{};
    const uint32_t header_size = rmw_rosette::service_header_size(change.dialect);
    if ((from_cyclone
         && !rmw_rosette::read_cyclone_request_header(change.payload.data, change.payload.size,
                                                      cyclone))
        || !rmw_rosette::deserialize_message(impl->response_codec, change.payload.data,
                                             change.payload.size, ros_response, header_size)) {
        RMW_SET_ERROR_MSG("rmw_rosette: rmw_take_response: malformed reply");
        return RMW_RET_ERROR;
    }

    if (from_cyclone) {
        rmw_rosette::guid_to_request_writer(impl->request_writer->guid(),
                                            request_header->request_id.writer_guid);
        request_header->request_id.sequence_number = cyclone.sequence;
    } else {
        rmw_rosette::guid_to_request_writer(change.related_sample_identity.writerGuid,
                                            request_header->request_id.writer_guid);
        request_header->request_id.sequence_number =
            change.related_sample_identity.sequenceNumber.to_int64();
    }

    request_header->source_timestamp = rmw_rosette::timestamp_to_ns(change.source_timestamp);
    request_header->received_timestamp = 0;
    *taken = true;
    return RMW_RET_OK;
}

/**
 * @brief Reports whether a server for the client's service is reachable.
 *
 * rclcpp's `wait_for_service()` and rclpy's `Client.wait_for_service()` poll
 * this. A server is available once the request writer has matched a server's
 * request reader and the reply reader has matched its reply writer; before
 * then a request could be sent but its reply would be lost.
 *
 * @param[in]  node         The node the client was created in; checked as a handle.
 * @param[in]  client       Client to check.
 * @param[out] is_available `true` when both endpoints are matched.
 * @return `RMW_RET_OK`; `RMW_RET_INVALID_ARGUMENT` for null arguments;
 *   `RMW_RET_INCORRECT_RMW_IMPLEMENTATION` for another rmw's node or client.
 *
 * References:
 * - rmw/rmw.h (Humble), `rmw_service_server_is_available`
 */
rmw_ret_t rmw_service_server_is_available(const rmw_node_t* node, const rmw_client_t* client,
                                          bool* is_available) {
    const rmw_ret_t checked = rmw_rosette::check_node_and_handle(node, client, __func__, "client",
                                                                 {{is_available, "is_available"}});
    if (checked != RMW_RET_OK) {
        return checked;
    }

    const auto* impl = static_cast<const rmw_rosette::Client*>(client->data);
    rmw_rosette::ContextLock lock(*impl->node->context);
    *is_available = impl->request_writer && impl->reply_reader &&
                    impl->request_writer->matched_reader_count() > 0u &&
                    impl->reply_reader->matched_writer_count() > 0u;
    return RMW_RET_OK;
}

/// @brief Reports the effective QoS of the request writer.
rmw_ret_t rmw_client_request_publisher_get_actual_qos(const rmw_client_t* client,
                                                      rmw_qos_profile_t* qos) {
    const rmw_ret_t checked = rmw_rosette::check_handle(client, __func__, "client", {{qos, "qos"}});
    if (checked != RMW_RET_OK) {
        return checked;
    }

    *qos = rmw_rosette::effective_qos(static_cast<const rmw_rosette::Client*>(client->data)->qos,
                                      true, 0);
    return RMW_RET_OK;
}

/// @brief Reports the effective QoS of the reply reader.
rmw_ret_t rmw_client_response_subscription_get_actual_qos(const rmw_client_t* client,
                                                          rmw_qos_profile_t* qos) {
    const rmw_ret_t checked = rmw_rosette::check_handle(client, __func__, "client", {{qos, "qos"}});
    if (checked != RMW_RET_OK) {
        return checked;
    }

    *qos = rmw_rosette::effective_qos(static_cast<const rmw_rosette::Client*>(client->data)->qos,
                                      false, RMW_ROSETTE_MAX_PENDING_CHANGES);
    return RMW_RET_OK;
}

#if RMW_ROSETTE_HAS(CLIENT_GID)
/**
 * @brief Reports a client's GID: the GUID of its request writer.
 *
 * A server sees the same GUID in the `writer_guid` of every request this
 * client sends (rmw_take_request()), so rcl's service introspection can tie a
 * client to the requests it made, as it does with stock rmws.
 *
 * @param[in]  client Client to query.
 * @param[out] gid    Receives the request writer's GUID via guid_to_rmw_gid().
 * @return `RMW_RET_OK`; `RMW_RET_INVALID_ARGUMENT` if any argument is null;
 *   `RMW_RET_INCORRECT_RMW_IMPLEMENTATION` for another rmw's client.
 *
 * Verification:
 * - Correct means: the first 16 octets of the GID equal the `writer_guid` the
 *   server reads from this client's requests.
 * - Covered by: rmw_rosette/test/test_client_gid.cpp.
 *
 * References:
 * - rmw/rmw.h (Jazzy), `rmw_get_gid_for_client`
 * - rmw_fastrtps_shared_cpp/src/rmw_client.cpp (Jazzy), `__rmw_get_gid_for_client`
 */
rmw_ret_t rmw_get_gid_for_client(const rmw_client_t* client, rmw_gid_t* gid) {
    const rmw_ret_t checked = rmw_rosette::check_handle(client, __func__, "client", {{gid, "gid"}});
    if (checked != RMW_RET_OK) {
        return checked;
    }

    const auto*              impl = static_cast<const rmw_rosette::Client*>(client->data);
    rmw_rosette::ContextLock lock(*impl->node->context);
    rmw_rosette::guid_to_rmw_gid(impl->request_writer->guid(), *gid);
    return RMW_RET_OK;
}
#endif

}  // extern "C"
