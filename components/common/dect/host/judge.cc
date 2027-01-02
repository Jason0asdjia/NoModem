// SPDX-License-Identifier: AGPL-3.0-or-later
// Our packets into DECTNRP's receiver, DECTNRP's into ours (Maxim Penner, github.com/maximpenner/DECT-NR-Plus-SDR, AGPL-3.0).
// judge mac: the MAC messages, both ways. judge <up: ours to them | down: theirs to us | self: ours to us | they: theirs to them> <rounds> <MCS> <subslots> <type> <carrier Hz, at most> [SNR dB ...]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <array>
#include <atomic>
#include <complex>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <variant>
#include <vector>
#include <unordered_map>
#define private public
#include "dectnrp/radio/buffer_rx.hpp"
#include "dectnrp/radio/buffer_tx.hpp"
#define protected public
#include "dectnrp/sections_part4/mac_messages_and_ie/association_release_message.hpp"
#include "dectnrp/sections_part4/mac_messages_and_ie/association_request_message.hpp"
#include "dectnrp/sections_part4/mac_messages_and_ie/association_response_message.hpp"
#include "dectnrp/sections_part4/mac_messages_and_ie/cluster_beacon_message.hpp"
#include "dectnrp/sections_part4/mac_messages_and_ie/mmie_pool_tx.hpp"
#include "dectnrp/sections_part4/mac_messages_and_ie/random_access_resource_ie.hpp"
#include "dectnrp/sections_part4/mac_messages_and_ie/rd_capability_ie.hpp"
#include "dectnrp/sections_part4/mac_messages_and_ie/resource_allocation_ie.hpp"
#include "dectnrp/sections_part4/mac_messages_and_ie/route_info_ie.hpp"
#include "dectnrp/sections_part4/mac_messages_and_ie/user_plane_data.hpp"
#undef protected
#undef private
#include "dectnrp/phy/harq/process_pool.hpp"
#include "dectnrp/sections_part4/physical_header_field/plcf_10.hpp"
#include "dectnrp/sections_part4/physical_header_field/plcf_20.hpp"
#include "dectnrp/sections_part4/physical_header_field/plcf_21.hpp"
#include "dectnrp/phy/rx/rx_synced/rx_synced.hpp"
#include "dectnrp/phy/rx/sync/sync_chunk.hpp"
#include "dectnrp/phy/tx/tx.hpp"
#include "dectnrp/radio/hw_simulator.hpp"
#include "dectnrp/sections_part3/derivative/packet_sizes.hpp"
#include "dectnrp/simulation/vspace.hpp"
#include "wire.h"

using namespace dectnrp;
static const char* const device = DEVICE;	// its class for the nRF91: up to 16 subslots
static constexpr uint32_t rate = 3456000, network = 0x12345678, chunk = 2880, place = 7 * 720;	// samples; a packet every 7 subslots

static float even(float most) { return most * (2.0f * rand() / RAND_MAX - 1.0f); }
static sp3::packet_sizes_def_t shape(int subslots, int mcs) { return {.u = 1, .b = 1, .PacketLengthType = 0, .PacketLength = uint32_t(subslots), .tm_mode_index = 0, .mcs_index = uint32_t(mcs), .Z = 2048}; }
static void make(int type, int subslots, int mcs, uint8_t* control, uint8_t* block, int bytes) {
	for (int i = 0; i < 10; i++) control[i] = rand();
	for (int i = 0; i < bytes; i++) block[i] = rand();
	control[0] = (type == 2 && rand() % 2 ? 0x20 : 0) | (subslots - 1);	// format 000 or 001, the length in subslots
	control[1] = network & 0xff;
	control[4] = (control[4] & 0xf0) | mcs;
	if (type == 2) control[7] = 0, control[8] = 0x10 | (control[8] & 15), control[9] = (control[9] & 0xf0) | (1 + rand() % 12);	// one stream, redundancy version 0; feedback format 1
	control[2] |= 1, control[5] |= 1, control[2] &= 0x7f, control[5] &= 0x7f, control[4] |= 0x40;	// identities, powers that exist
	if (type == 1) control[4] &= 0xf7, memset(control + 5, 0, 5);
}

struct sender {
	sp3::packet_sizes_t most = sp3::get_maximum_packet_sizes(device);
	phy::harq::process_pool_t pool{most, 1, 1};
	simulation::vspace_t space{123, 123, "awgn", "awgn", "relative"};
	std::unique_ptr<radio::hw_simulator_t> hw;
	std::unique_ptr<phy::tx_t> tx;
	sender() {
		radio::hw_config_t config{};
		config.nof_buffer_tx = 1;
		radio::hw_config_t::sim_samp_rate_lte = false;
		hw = std::make_unique<radio::hw_simulator_t>(config, space);
		hw->set_nof_antennas(1);
		hw->set_samp_rate(rate);
		hw->initialize_buffer_tx_pool(sp3::get_N_samples_in_packet_length_max(most, rate));
		tx = std::make_unique<phy::tx_t>(most, 2, phy::resampler_param_t(rate, 1, 1));
		tx->add_new_network_id(network);
	}
	std::vector<std::complex<float>> packet(const uint8_t* control, int type, int subslots, int mcs, const uint8_t* block, int bytes) {
		auto* p = pool.get_process_tx(type, network, shape(subslots, mcs), phy::harq::finalize_tx_t::reset_and_terminate);
		memcpy(p->get_a_plcf(), control, 5 * type);
		if (int(p->get_packet_sizes().N_TB_byte) != bytes) printf("SIZES DIFFER: %u bytes, ours %d\n", p->get_packet_sizes().N_TB_byte, bytes), exit(1);
		memcpy(p->get_a_tb(), block, bytes);
		const phy::tx_meta_t meta{.optimal_scaling_DAC = false, .DAC_scale = 1.0f, .iq_phase_rad = 0, .iq_phase_increment_s2s_post_resampling_rad = 0, .GI_percentage = 10};
		const radio::buffer_tx_meta_t when{.tx_order_id = 0, .tx_order_id_expect_next = -1, .tx_time_64 = 0, .busy_wait_us = 0};
		auto* out = hw->buffer_tx_pool->get_buffer_tx_to_fill();
		tx->generate_tx_packet(phy::tx_descriptor_t(*p, 0, meta, when), *out);
		const auto* from = reinterpret_cast<std::complex<float>*>(out->ant_streams[0]);
		std::vector<std::complex<float>> v(from, from + (subslots * 720 - 64));	// without the guard
		hw->set_all_buffers_as_transmitted();
		p->finalize();
		float power = 0;
		for (auto x : v) power += std::norm(x);
		for (auto& x : v) x /= std::sqrt(power / v.size());
		return v;
	}
};

struct heard { double at; int type; std::array<uint8_t, 10> control; bool good; std::vector<uint8_t> block; float snr; };
// Everything DECTNRP's receiver finds in the samples.
static std::vector<heard> listen(const std::vector<std::complex<float>>& iq, int subslots, int mcs) {
	phy::worker_pool_config_t config{};
	config.radio_device_class = sp3::get_radio_device_class(device);
	config.maximum_packet_sizes = sp3::get_maximum_packet_sizes(device);
	config.os_min = 2;
	config.chestim_mode_lr_default = true, config.chestim_mode_lr_t_stride_default = 2;
	config.resampler_param = phy::resampler_param_t(rate, 1, 1);
	radio::buffer_rx_t buffer(0, 1, iq.size(), rate, 1000, 0, 100);
	auto* const to = reinterpret_cast<std::complex<float>*>(buffer.ant_streams[0]);
	for (size_t i = 0; i < iq.size(); i++) to[i] = 0.1f * iq[i];
	const auto now = [&](int64_t t) { buffer.rx_time_passed_64.store(std::min(t, int64_t(iq.size()))); };	// it checks that it is not late: the time goes with it
	now(3 * chunk);
	phy::sync_chunk_t search(buffer, config, chunk, chunk, 0, 180, [](const int64_t) {});
	phy::rx_synced_t rx(buffer, config, 180);
	rx.add_new_network_id(network);
	phy::harq::process_pool_t pool{config.maximum_packet_sizes, 1, 1};
	std::vector<heard> all;
	search.wait_for_first_chunk_nto(0);
	while (true) {
		if (search.is_chunk_completely_processed() && search.get_chunk_time_end() + 3 * chunk > int64_t(iq.size())) break;
		now(search.get_chunk_time_start() + 3 * chunk + place);
		auto report = search.search();
		if (!report || (!all.empty() && report->fine_peak_time_64 < all.back().at + 360)) continue;	// pieces overlap: found twice
		const auto pcc = rx.demoddecod_rx_pcc(*report);
		for (int type = 1; type <= 2; type++) {
			const auto* base = pcc.plcf_decoder.get_plcf_base(type);
			if (!base || int(base->get_PacketLength()) != subslots || int(base->DFMCS) != mcs) continue;
			heard h{double(report->fine_peak_time_64), type, {}, false, {}, 0};
			base->pack(h.control.data());	// its buffer status comes out one lower than it went in
			auto* p = pool.get_process_rx(type, network, shape(subslots, mcs), 0, phy::harq::finalize_rx_t::reset_and_terminate);
			const phy::maclow_phy_t go(p);
			const auto pdc = rx.demoddecod_rx_pdc(go);
			h.good = pdc.crc_status, h.snr = pdc.snr_dB;
			h.block.assign(p->get_hb_tb()->get_a(), p->get_hb_tb()->get_a() + p->get_packet_sizes().N_TB_byte);
			p->finalize(h.good);
			all.push_back(h);
			break;
		}
		rx.reset_for_next_pcc();
	}
	return all;
}

#define CHECK(x) ((x) ? (void)0 : (void)(bad++, printf("  NOT SO: %s\n", #x)))
// Each of our messages goes to DECTNRP's class for it. (Its reader of whole packets refuses every beacon: it takes the network's 24 bits for the upper ones of 32.)
static int mac() {
	using namespace sp4;
	int bad = 0;
	uint8_t control[10], block[512];
	static const char* const names[] = {"", "beacon", "request", "response", "refusal", "data", "release"};
	for (int what = 1; what <= 6; what++) {
		const int type = wire_mac_make(what, control, block), size = 37;
		int seen = 0, i = what == 1 ? 8 : what == 5 ? 3 : 11;
		CHECK(type == (what == 1 ? 1 : 2));
		plcf_10_t c10;
		plcf_21_t c21;
		if (type == 1) CHECK(c10.unpack(control)), CHECK(c10.TransmitterIdentity == 0x1234 && c10.ShortNetworkID == 0x78 && c10.DFMCS == 1 && c10.get_PacketLength() == 2);
		else if (what == 5) {	// user data: HARQ process 0, new data; and a NACK for ours
			plcf_20_t c20;
			CHECK(c20.unpack(control)), CHECK(c20.TransmitterIdentity == (control[2] << 8 | control[3]) && c20.ReceiverIdentity == (control[5] << 8 | control[6]) && c20.DFRedundancyVersion == 0 && c20.DFNewDataIndication == 1 && c20.DFHARQProcessNumber == 0);
			CHECK(c20.FeedbackFormat == 6 && c20.feedback_info_pool.feedback_info_f6.HARQ_Process_number == 0 && c20.feedback_info_pool.feedback_info_f6.MCS == 2);
		} else CHECK(c21.unpack(control)), CHECK(c21.TransmitterIdentity == (control[2] << 8 | control[3]) && c21.ReceiverIdentity == (control[5] << 8 | control[6]) && c21.DFMCS == 1 && c21.get_PacketLength() == 2);
		for (int kind, whole; i < size && block[i] >> 6 <= 1 && (kind = block[i] & 63); i += whole) {
			const int head = 1 + (block[i] >> 6);	// without a length its class says how long it is
			const uint8_t* const m = block + i + head;
			whole = head + (head > 1 ? block[i + 1] : 0);
			const auto fits = [&](const auto& x) { if (head == 1) whole += x.get_packed_size(); else CHECK(x.get_packed_size() == block[i + 1]); };
			if (cluster_beacon_message_t b; kind == 9) b.set_mu(1), CHECK(b.unpack(m)), fits(b), seen |= 1, CHECK(b.system_frame_number == 77 && b.cluster_beacon_period == network_beacon_message_t::cluster_beacon_period_t::_100_ms);
			if (association_request_message_t q; kind == 10) CHECK(q.unpack(m)), fits(q), seen |= 4, CHECK(q.setup_cause == association_request_message_t::setup_cause_t::initial && q.flow_ids.size() == 1);
			if (kind == 11 && what == 3) seen |= 8, whole += head == 1, CHECK(m[0] == 0x9c);	// accepted, all flows (7): its class does not take that
			else if (association_response_message_t q; kind == 11) CHECK(q.unpack(m)), fits(q), seen |= 8, CHECK(bool(q.reject_info) == (what == 4));
			if (association_release_message_t q; kind == 12) CHECK(q.unpack(m)), fits(q), seen |= 128;
			if (resource_allocation_ie_t a; kind == 18) a.set_mu(1), CHECK(a.unpack(m)), fits(a), seen |= 32, CHECK(a.allocation_dl && a.allocation_dl->start_subslot == 28 && a.allocation_dl->length == 2 && a.allocation_ul && a.allocation_ul->start_subslot == 32 && a.repeat_info && a.repeat_info->repetition == 2 && a.repeat_info->validity == 255 && a.sfn_offset == 78 && !a.short_rd_id);
			if (random_access_resource_ie_t r; kind == 19) r.set_mu(1), CHECK(r.unpack(m)), fits(r), seen |= 2, CHECK(r.allocation.start_subslot == 4 && r.allocation.length == 6 && r.max_rach_length == 4 && r.repeat_info && r.repeat_info->repetition == 2 && r.repeat_info->validity == 20 && r.response_window_length == 15 && r.sfn_offset == 78 && r.cw_min == random_access_resource_ie_t::cw_min_t::_8 && r.cw_max == random_access_resource_ie_t::cw_max_t::_256), CHECK(r.dect_delay == random_access_resource_ie_t::dect_delay_t::response_window_starts_after_half_frame);
			if (kind == 20) block[i + head + 3] -= 1 << 4;	// it knows no power class IV yet: make it III
			if (rd_capability_ie_t c; kind == 20) CHECK(c.unpack(m)), fits(c), seen |= 16, CHECK(c.release == rd_capability_ie_t::release_t::release_1 && c.supports_scheduled_data_transfer_service && c.operating_modes == (what == 3 ? rd_capability_ie_t::operating_mode_t::ft_operation : rd_capability_ie_t::operating_mode_t::pt_operation));
			if (route_info_ie_t t; kind == 17) CHECK(t.unpack(m)), fits(t), seen |= 256, CHECK(t.sink_address == 0x11223344 && t.route_cost == 0 && t.application_sequence_number == 9);
			if (kind == 3) seen |= 64, CHECK(block[i + 1] == 13 && m[0] == 0x32 && m[1] == 0x34 && !memcmp(m + 2, "hello there", 11));
		}
		static const int due[] = {0, 3 | 256, 4 | 16, 8 | 16 | 32, 8, 64, 128};
		printf("our %s: messages %d of %d\n", names[what], seen, due[what]);
		CHECK(seen == due[what]);
	}
	// Theirs into ours. First its answers to a piece of ours: ACK and NACK in formats 1 and 3.
	for (int yes = 0; yes < 2; yes++)
		for (int format = 1; format <= 3; format += 2) {
			plcf_20_t c;
			c.HeaderFormat = 0, c.PacketLengthType = 0, c.PacketLength_m1 = 1, c.ShortNetworkID = 0x78, c.TransmitterIdentity = 0x1234, c.set_TransmitPower(0), c.DFMCS = 1, c.ReceiverIdentity = 0x5678;
			c.NumberOfSpatialStreams = c.DFRedundancyVersion = c.DFNewDataIndication = c.DFHARQProcessNumber = 0, c.FeedbackFormat = format;
			auto& one = c.feedback_info_pool.feedback_info_f1;
			one.HARQ_Process_number = 0, one.Transmission_feedback = feedback_info_t::transmission_feedback_t(yes), one.Buffer_Size = 0, one.MCS = 2;
			auto& two = c.feedback_info_pool.feedback_info_f3;
			two.HARQ_Process_number_0 = 1, two.Transmission_feedback_0 = feedback_info_t::transmission_feedback_t(!yes), two.HARQ_Process_number_1 = 0, two.Transmission_feedback_1 = feedback_info_t::transmission_feedback_t(yes), two.MCS = 2;
			c.pack(control);
			printf("their answer %d in format %d: %s\n", yes, format, wire_mac_answered(control) ? "confirmed" : "not confirmed");
			CHECK(wire_mac_answered(control) == bool(yes));
		}
	sp4::mmie_pool_tx_t pool;
	auto& b = pool.get<cluster_beacon_message_t>(0, 1);
	b.set_system_frame_number(201u), b.has_power_constraints = false, b.network_beacon_period = network_beacon_message_t::network_beacon_period_t::_100_ms, b.cluster_beacon_period = network_beacon_message_t::cluster_beacon_period_t::_50_ms;
	b.clusters_max_tx_power = network_beacon_message_t::clusters_max_tx_power_t::_19_dBm, b.frame_offset = 5, b.time_to_next = 50000;
	b.count_to_trigger = cluster_beacon_message_t::count_to_trigger_t::_1_times, b.rel_quality = b.min_quality = cluster_beacon_message_t::quality_threshold_t::_0_dB;
	auto& r = pool.get<random_access_resource_ie_t>(0, 1);
	r.repeat_info = random_access_resource_ie_t::repeat_info_t{resource_allocation_ie_t::repeat_type_t::repeated_in_following_frames, 3, 9};
	r.allocation = {12, resource_allocation_ie_t::length_type_t::length_in_slots, 10}, r.max_rach_length_type = resource_allocation_ie_t::length_type_t::length_in_slots, r.max_rach_length = 4;
	r.cw_min = random_access_resource_ie_t::cw_min_t::_0, r.cw_max = random_access_resource_ie_t::cw_max_t::_1792, r.dect_delay = random_access_resource_ie_t::dect_delay_t::response_window_starts_after_3_subslots, r.response_window_length = 10;
	memset(block, 0, sizeof(block));
	const uint8_t start[8] = {1, 0x12, 0x34, 0x56, 0x11, 0x22, 0x33, 0x44};
	memcpy(block, start, 8);
	int n = 8;
	b.pack_mmh_sdu(block + n), n += b.get_packed_size_of_mmh_sdu();
	r.pack_mmh_sdu(block + n), n += r.get_packed_size_of_mmh_sdu();
	block[n] = 0x40, block[n + 1] = 50 - n - 2;
	int v[12];
	char said[128];
	const uint8_t beacon[10] = {3, 0x78, 0x12, 0x34, 0x71};
	const int what = wire_mac_heard(false, 1, beacon, block, 50, v, said);
	printf("their beacon: %s; frame %d, every %d frames; random access from %d, %d long, every %d, window %d, half a frame %d\n", names[what], v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
	CHECK(what == 1 && v[0] == 201 && v[1] == 5 && v[2] == 12 && v[3] == 20 && v[4] == 3 && v[5] == 11 && v[6] == 0);
	auto& a = pool.get<association_response_message_t>(0);
	a.nof_flows_accepted = association_response_message_t::nof_flows_accepted_t::as_included, a.tx_power = false;	// its own check takes only 2 bytes
	a.flow_ids.insert(association_request_message_t::flow_id_t(1));
	auto& g = pool.get<resource_allocation_ie_t>(0, 1);
	g.allocation_dl = resource_allocation_ie_t::allocation_t{20, resource_allocation_ie_t::length_type_t::length_in_subslots, 4};
	g.allocation_ul = resource_allocation_ie_t::allocation_t{40, resource_allocation_ie_t::length_type_t::length_in_slots, 1};
	g.repeat_info = resource_allocation_ie_t::repeat_info_t{resource_allocation_ie_t::repeat_type_t::repeated_in_following_frames, false, 4, 255}, g.is_additional_allocation = false;
	memset(block, 0, sizeof(block));
	const uint8_t unicast[11] = {2, 0x10, 0, 0x55, 0x66, 0x77, 0x88, 0x11, 0x22, 0x33, 0x44}, answer[10] = {0x21, 0x78, 0x12, 0x34, 0xa1, 0x56, 0x78};
	memcpy(block, unicast, 11), n = 11;
	a.pack_mmh_sdu(block + n), n += a.get_packed_size_of_mmh_sdu();
	g.pack_mmh_sdu(block + n), n += g.get_packed_size_of_mmh_sdu();
	block[n] = 0xc0;
	const int second = wire_mac_heard(false, 2, answer, block, 37, v, said);
	printf("their response: %s; down %d, %d long, up %d, %d long, every %d\n", names[second], v[7], v[8], v[9], v[10], v[11]);
	CHECK(second == 3 && v[7] == 20 && v[8] == 4 && v[9] == 40 && v[10] == 2 && v[11] == 4);
	puts(bad ? "FAIL" : "PASS");
	return bad != 0;
}

int main(int argc, char** argv) {
	setvbuf(stdout, nullptr, _IOLBF, 0);
	if (argc == 2 && !strcmp(argv[1], "mac")) return mac();
	const std::string way = argc > 6 ? argv[1] : "";
	if (way != "up" && way != "down" && way != "self" && way != "they") return puts("judge <up|down|self|they> <rounds> <MCS> <subslots> <type> <carrier Hz> [SNR dB ...]"), 2;
	const int rounds = atoi(argv[2]), mcs = atoi(argv[3]), subslots = atoi(argv[4]), type = atoi(argv[5]), bytes = wire_bytes(subslots, mcs);
	const float most = atof(argv[6]);
	const char* const ppm = getenv("PPM");
	const char* const rms = getenv("RMS");
	int worst = 0;
	sender them;
	for (int a = 7; a < argc || a == 7; a++) {
		struct wire w = {argc > 7 ? float(atof(argv[a])) : 99.0f, 0, 0, ppm ? float(atof(ppm)) : 20.0f, rms ? float(atof(rms)) : 40.0f, 8};
		std::vector<std::array<uint8_t, 10>> controls(rounds);
		std::vector<std::vector<uint8_t>> blocks(rounds, std::vector<uint8_t>(bytes));
		int control = 0, block = 0, wrong = 0;
		float off_us = 0, off_hz = 0, snr = 0;
		std::vector<std::complex<float>> air(way == "up" || way == "they" ? (size_t(rounds) * place / chunk + 30) * chunk : 0);
		std::vector<double> at(rounds);
		for (int r = 0; r < rounds; r++) {
			make(type, subslots, mcs, controls[r].data(), blocks[r].data(), bytes);
			w.hz = even(most), w.delay_us = 60 + 150.0f * rand() / RAND_MAX;
			at[r] = chunk + double(r) * place + w.delay_us * 3.456;
			if (way == "up") {
				if (!wire_send(&w, controls[r].data(), type, network, blocks[r].data(), reinterpret_cast<float*>(&air[chunk + size_t(r) * place]), place)) return puts("not sent"), 1;
				continue;
			}
			if (way == "they") {	// the delay in whole samples, no crystal error
				const auto v = them.packet(controls[r].data(), type, subslots, mcs, blocks[r].data(), bytes);
				const int from = int(w.delay_us * 3.456);
				at[r] = chunk + double(r) * place + from;
				for (size_t i = 0; i < v.size(); i++) air[chunk + size_t(r) * place + from + i] = v[i] * std::polar(1.0f, 6.2831853f * w.hz / rate * float(i));
				continue;
			}
			std::vector<std::complex<float>> iq(place);
			const struct wire plain = {99, 0, 0, 0, 0, 0};
			if (way == "down") iq = them.packet(controls[r].data(), type, subslots, mcs, blocks[r].data(), bytes), iq.resize(place);
			else wire_send(&plain, controls[r].data(), type, network, blocks[r].data(), reinterpret_cast<float*>(iq.data()), place);
			const wire_heard h = wire_hear(&w, reinterpret_cast<float*>(iq.data()), place, network);
			if (getenv("SHOW")) printf("  found %d, start %.2f (%.2f) us, carrier %.0f (%.0f) Hz, type %d, %d bytes, SNR %.1f\n", h.found, h.start_us, w.delay_us, h.hz, w.hz, h.type, h.bytes, h.snr);
			const bool same = h.found & 2 && h.type == type && !memcmp(h.control, controls[r].data(), 5 * type);
			const bool all = same && h.found & 4 && h.bytes == bytes && !memcmp(h.block, blocks[r].data(), bytes);
			control += same, block += all, wrong += (h.found & 2 && !same) || (h.found & 4 && !all);
			if (same) off_us = std::max(off_us, std::fabs(h.start_us - w.delay_us)), off_hz = std::max(off_hz, std::fabs(h.hz - w.hz)), snr += h.snr;
		}
		if (way == "up" || way == "they") {
			wire_noise(&w, reinterpret_cast<float*>(air.data()), air.size());
			std::vector<bool> seen(rounds);
			for (const auto& h : listen(air, subslots, mcs)) {
				const int r = int(std::floor((h.at - chunk) / place));
				if (r < 0 || r >= rounds) { wrong++; continue; }
				const bool same = h.type == type && !memcmp(h.control.data(), controls[r].data(), type == 1 ? 5 : 9) && !((h.control[9] ^ controls[r][9]) & 15), all = same && h.good && h.block == blocks[r];
				if (getenv("SHOW") && !same) { printf("  type %d:", h.type); for (int i = 0; i < 10; i++) printf(" %02x/%02x", h.control[i], controls[r][i]); puts(""); }
				control += same, block += all, wrong += !same || (h.good && !all);
				seen[r] = same;
				if (same) off_us = std::max(off_us, float(std::fabs(h.at - at[r]) / 3.456)), snr += h.snr;
			}
			for (int r = 0; getenv("SHOW") && r < rounds; r++)
				if (!seen[r]) { printf("  not seen:"); for (int i = 0; i < 10; i++) printf(" %02x", controls[r][i]); puts(""); }
		}
		printf("%-4s MCS %d, %d subslots (%3d bytes), type %d, SNR %5.1f: control %3d, block %3d of %d, wrong %d; start off by %.2f us, carrier %.0f Hz at most; SNR said %.1f\n", way.c_str(), mcs, subslots, bytes, type, w.snr, control, block, rounds,
		       wrong, off_us, off_hz, control ? snr / control : 0.0f);
		fflush(stdout);
		worst = std::max(worst, rounds - block);
	}
	return worst != 0;
}
