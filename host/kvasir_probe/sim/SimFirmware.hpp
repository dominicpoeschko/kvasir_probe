#pragma once
// A firmware for the simulated target that does one thing: it logs. An RTT control block with one up ring in the
// simulated RAM, the image's boot words in front of it (the RTT epoch, the count of boots that logged), and lines in
// uc_log's frames written into the ring the way a firmware writes them: the bytes first, then the write offset.
// With it go the three files a uc_log_printer needs to read that log: a map that names the symbols it looks for, the
// string catalog with the one line there is, and an image file. The image is this firmware's by its build id
// (uc_log/detail/BuildId.hpp): the file holds a GNU build-id note, and every boot copies the id into the boot words -
// the printer's firmware check finds the two equal and reads no flash, which the simulated target does not have.
// The firmware can be built anew (Image): the files are the next image's then, and the target runs the one it has until
// that is flashed.
//
// A frame (remote_fmt/wire.hpp): 0x58, the string's id in two bytes, its values as the string's descriptors say
// (remote_fmt/descriptor.hpp: the time stamp `i8` - 8 bytes, the line's number `u4` - LEB128), 0xAA.
//
// The ring is the firmware's side of a reader that must not lose a line: a line that does not fit is not written, and
// log() says so - the caller tries again. (A firmware of uc_log drops and counts; a test wants every line.) A halted
// core logs nothing, as on a board.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <kvasir_probe/sim/SimServer.hpp>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <uc_log/host_rtt/AnnouncedReset.hpp>
#include <vector>

namespace KvasirProbe {

class SimFirmware {
public:
    static constexpr std::uint32_t ram{0x2000'0000};
    /// uc_log_boot_words (uc_log/detail/RttEpoch.hpp): [0] the RTT epoch, [1] the count of boots that logged with
    /// the mark of the boot that moved it last, [2] its check word, [3] and [4] the build id, each XOR the epoch.
    static constexpr std::uint32_t bootWords{ram};
    static constexpr std::uint32_t ring{ram + 0x2000};
    static constexpr std::uint32_t ringSize{4096};
    /// Where the image file has its build-id note (`_LINKER_build_id_` in the map): in flash, as in an image for
    /// the chip. Nothing reads it from the target while the copy in the boot words is the file's.
    static constexpr std::uint32_t note{0x1000'0100};
    static constexpr std::uint16_t lineId{0x8001};
    /// The loop its cores run in, as a profile of them sees it: this many instructions from here.
    static constexpr std::uint32_t loop{0x1000'0200};
    static constexpr std::uint32_t loopInstructions{256};

    /// One build of it. Each has an id of its own, its RAM laid out otherwise and another text for its line, as a
    /// change of the source has it: an image read with the files of another one is seen in the log.
    struct Image {
        std::uint8_t number{};   // 0: the first, which the target runs from the start

        /// kvasir_announced_reset (Kvasir_SDK Runtime/AnnouncedReset.hpp, uc_log host_rtt/AnnouncedReset.hpp): magic,
        /// armed, request, ack - for a firmware that announces its resets (probe_sim --announce).
        [[nodiscard]] constexpr std::uint32_t announcedBlock() const {
            return ram + 0x0200 + shift();
        }

        [[nodiscard]] constexpr std::uint32_t controlBlock() const {
            return ram + 0x1000 + shift();
        }

        /// The up ring's descriptor in the control block.
        [[nodiscard]] constexpr std::uint32_t descriptor() const { return controlBlock() + 24; }

        /// The note's hash, 20 bytes as the linker's SHA-1; its first 8 are the id.
        [[nodiscard]] constexpr std::array<std::uint8_t,
                                           20>
        buildId() const {
            return {0x4B, 0x76, 0x61, 0x73, 0x69, 0x72, number, 0x70, 0x72, 0x6F,
                    0x62, 0x65, 0x5F, 0x73, 0x69, 0x6D, 0x00,   0x00, 0x00, 0x01};
        }

        /// Four bytes of the build id as the word a little-endian core reads there.
        [[nodiscard]] constexpr std::uint32_t idWord(std::size_t at) const {
            auto const    id = buildId();
            std::uint32_t word{};
            for(std::size_t i = 0; i != 4; ++i) {
                word |= std::uint32_t{id[at + i]} << (8U * static_cast<unsigned>(i));
            }
            return word;
        }

        /// The image whose build id begins with these two words; nullopt: none.
        [[nodiscard]] static constexpr std::optional<Image> of(std::uint32_t first,
                                                               std::uint32_t second) {
            Image const image{.number = static_cast<std::uint8_t>((second >> 16U) & 0xFFU)};
            return image.idWord(0) == first && image.idWord(4) == second ? std::optional{image}
                                                                         : std::nullopt;
        }

        /// What its line says.
        [[nodiscard]] std::string text() const {
            return number == 0 ? std::string{"simulated line {}"}
                               : "line {} of build " + std::to_string(unsigned{number});
        }

    private:
        [[nodiscard]] constexpr std::uint32_t shift() const { return 0x0100U * (number % 8U); }
    };

    /// Power-on: the first boot.
    explicit SimFirmware(SimServer& server) : server_{server} {
        server_.setWord(bootWords, 0);
        server_.setWord(bootWords + 4, 0);
        server_.setWord(bootWords + 8, 0);   // no check word that fits: the count starts
        server_.runLoop(loop, loop + (2U * (loopInstructions - 1U)));
        boot();
    }

    /// A reset of the target from outside every client (power-on, a watchdog, the button: --boot-every) and the boot
    /// behind it: the core reset - S_RESET_ST for every client -, then the boot's init (initAfterReset).
    void boot() {
        static_cast<void>(server_.hold([this](SimServer::Target& target) {
            resetAndBoot(target);
            return true;
        }));
    }

    /// Another tool's flashing of `image`, and the boot behind it. The RAM the control block of the image before was in
    /// is something else's now.
    void flash(Image image) {
        static_cast<void>(server_.hold([this, image](SimServer::Target& target) {
            target.setBytes(image_.controlBlock(), std::array<std::byte, 24 + 24>{});
            image_ = image;
            resetAndBoot(target);
            return true;
        }));
    }

    /// A client reset the core and this firmware has not booted behind it yet: what it waits for is the boot's
    /// before, not its own any more.
    [[nodiscard]] bool resetSeen() const { return server_.coreResets() != resetsSeen_; }

    /// On a target that is flashed (SimServer::useFlashChip): a boot once the chip runs its image behind a reset of
    /// the core this firmware has not seen - a flashing wrote over the RAM its log is in, and the writer's own resets
    /// leave the core at its stub, not in the image. True: it booted.
    bool bootBehindReset() {
        return server_.hold([this](SimServer::Target& target) {
            // Held from the look to the last write: a client's reset (a flashing's FlashBegin) between them would be
            // taken for the one this boot is behind, and the init would write over the writer's stub and buffer
            // (Rp2350Flash.hpp FlashRam, from 0x20000000) - on a chip that reset cuts the init.
            if(target.coreResets() == resetsSeen_ || !target.firmwareRuns()) { return false; }
            // The client's reset was the chip's reset, and the boot behind it is none: S_RESET_ST "resets to one on a
            // Warm reset" and "clears to zero when read" (DDI0553B.y D1.2.39, DHCSR) - set once, by the client's
            // reset, which that client's own look at it takes. A reset of the core here was a second one, a period of
            // this thread behind the client's: a printer whose session had begun in this boot took it for a reset
            // from outside and waited for a boot with another RTT epoch than this one's - for ever on a target that
            // boots no more.
            resetsSeen_ = target.coreResets();
            if(auto const first = target.flashWord(note + 16), second = target.flashWord(note + 20);
               first && second)
            {
                // (a flash no client wrote has no note: the image it began with)
                if(auto const flashed = Image::of(*first, *second)) { image_ = *flashed; }
            }
            // A host that armed the announced-reset block since the chip's reset armed this boot: on a board the
            // boot's init is over long before the host that reset the chip is back and arms it; here that host can be
            // back before this thread has seen the reset. (A host that listened to the boot before counts the same:
            // its printer arms the new boot with its next session anyway.)
            initAfterReset(target, true);
            return true;
        });
    }

    /// The next line into the ring: Image::text with its number, the numbers counting on across boots. False: the
    /// ring has no room for it, the core is halted, or the control block is not a boot's (nothing was written, the
    /// number is not used up).
    bool log() {
        if(server_.coreHalted()) { return false; }
        std::vector<std::byte> frame;
        frame.push_back(std::byte{0x58});
        frame.push_back(static_cast<std::byte>(lineId & 0xFFU));
        frame.push_back(static_cast<std::byte>(lineId >> 8U));
        for(unsigned i = 0; i != 8; ++i) {   // the time stamp: microseconds
            frame.push_back(static_cast<std::byte>((time_ >> (8U * i)) & 0xFFU));
        }
        for(auto rest = lines_;;) {   // LEB128
            auto const low = static_cast<std::uint8_t>(rest & 0x7FU);
            rest >>= 7U;
            frame.push_back(static_cast<std::byte>(rest != 0 ? low | 0x80U : low));
            if(rest == 0) { break; }
        }
        frame.push_back(std::byte{0xAA});

        auto const descriptor = image_.descriptor();
        auto const wr         = server_.word(descriptor + writeOffsetField);
        auto const rd         = server_.word(descriptor + readOffsetField);
        // offsets no ring has: the control block is not this boot's (a flashing wrote over the RAM, and the boot that
        // makes it new is still to come)
        if(wr >= ringSize || rd >= ringSize) { return false; }
        auto const space = (rd + ringSize - wr - 1U) % ringSize;
        if(space < frame.size()) { return false; }
        auto const first = std::min<std::size_t>(frame.size(), ringSize - wr);
        server_.setBytes(ring + wr, std::span{frame}.first(first));
        if(first != frame.size()) { server_.setBytes(ring, std::span{frame}.subspan(first)); }
        server_.setWord(descriptor + writeOffsetField,
                        (wr + static_cast<std::uint32_t>(frame.size())) % ringSize);
        if(!counted_) { countThisBoot(); }
        ++lines_;
        time_ += 1000;
        return true;
    }

    /// Whether a host listens for an announced reset (AnnouncedReset::printerListening).
    [[nodiscard]] bool listened() const {
        return server_.word(image_.announcedBlock()
                            + uc_log::host_rtt::announced_reset::armedOffset)
            == uc_log::host_rtt::announced_reset::hostArmed;
    }

    /// The next reset announced (AnnouncedReset::announce, the default pause): the request it waits on.
    std::uint32_t announce() {
        auto const request = server_.word(image_.announcedBlock() + 8) + 1U;
        server_.setWord(image_.announcedBlock() + 8, request);
        return request;
    }

    /// Whether the host answered `request`.
    [[nodiscard]] bool acknowledged(std::uint32_t request) const {
        return server_.word(image_.announcedBlock() + uc_log::host_rtt::announced_reset::ackOffset)
            == request;
    }

    /// Whether a reader has taken everything that was logged.
    [[nodiscard]] bool read() const { return unread(server_) == 0; }

    /// The bytes the firmware on `server` logged and no reader has taken, from any thread.
    [[nodiscard]] static std::uint32_t unread(SimServer& server) {
        std::uint32_t bytes{};
        server.hold([&](SimServer::Target& target) {
            // the image that runs, by the id its boot left in the boot words
            auto const epoch = target.word(bootWords);
            auto const runs
              = Image::of(target.word(bootWords + 12) ^ epoch, target.word(bootWords + 16) ^ epoch);
            auto const descriptor = runs.value_or(Image{}).descriptor();
            bytes                 = (target.word(descriptor + writeOffsetField) + ringSize
                                     - target.word(descriptor + readOffsetField))
                                  % ringSize;
            return true;
        });
        return bytes;
    }

    [[nodiscard]] std::uint32_t lines() const { return lines_; }

    [[nodiscard]] std::uint32_t boots() const { return boots_; }

    /// `image`'s `sim.map`, `sim.hex` and `sim_string_constants.json` into `directory`, in the order a build writes
    /// them: what a printer is started with.
    static bool writeFiles(std::filesystem::path const& directory,
                           Image                        image) {
        std::error_code error;
        std::filesystem::create_directories(directory, error);
        return write(directory / "sim.map", mapText(image))
            && write(directory / "sim.hex", hexText(image))
            && write(directory / "sim_string_constants.json", catalogText(image));
    }

    /// lld's lines: the 5 boot words, a control block of a header and one buffer (24 + 24 bytes), the announced-reset
    /// block, and the linker script's name for the build-id note (an assignment: its value is the line's address).
    [[nodiscard]] static std::string mapText(Image image) {
        // "<vma> <lma> <size> <align>", then 17 spaces in front of a symbol's name
        auto const line = [](std::uint32_t address, std::uint32_t size, std::string_view name) {
            std::array<char, 64> numbers{};
            auto const           n = std::snprintf(numbers.data(),
                                                   numbers.size(),
                                                   "%8x %8x %8x %5u",
                                                   address,
                                                   address,
                                                   size,
                                                   4U);
            return std::string{numbers.data(), static_cast<std::size_t>(std::max(n, 0))}
                 + std::string(17, ' ') + std::string{name} + "\n";
        };
        return std::string{"     VMA      LMA     Size Align Out     In      Symbol\n"}
             + line(note, 0, "_LINKER_build_id_ = .") + line(bootWords, 20, "uc_log_boot_words")
             + line(image.controlBlock(), 24 + 24, "uc_log::Detail::rttControlBlock")
             + line(image.announcedBlock(), 16, "kvasir_announced_reset");
    }

    /// One string: uc_log's prefix (file, line, level, time stamp, module, scopes), then the text.
    [[nodiscard]] static std::string catalogText(Image image) {
        return std::string{"{\n  \"StringConstants\": [\n    {\n      \"id\": "}
             + std::to_string(unsigned{lineId})
             + ",\n      \"fmt\": \"(\\\"sim_firmware\\\", 1, 3, {}[1/1000000]s, \\\"sim\\\", "
               "\\\"\\\"\\\"\\\"\\\"\\\")"
             + image.text()
             + "\",\n      \"args\": [\n        \"i8\",\n"
               "        \"u4\"\n      ]\n    }\n  ],\n  \"Sites\": {},\n  \"FrameCheck\": false,\n"
               "  \"Types\": {}\n}\n";
    }

    /// Intel HEX of the image, which is its build-id note at `note`: an extended linear address record, one data
    /// record, the end. The note (uc_log/detail/BuildId.hpp): name size 4, hash size, type 3, "GNU\0", the hash.
    [[nodiscard]] static std::string hexText(Image image) {
        auto const                      buildId = image.buildId();
        std::vector<std::uint8_t> const address{0x02,
                                                0x00,
                                                0x00,
                                                0x04,
                                                static_cast<std::uint8_t>(note >> 24U),
                                                static_cast<std::uint8_t>((note >> 16U) & 0xFFU)};
        std::vector<std::uint8_t>       data{static_cast<std::uint8_t>(16 + buildId.size()),
                                             static_cast<std::uint8_t>((note >> 8U) & 0xFFU),
                                             static_cast<std::uint8_t>(note & 0xFFU),
                                             0x00};
        auto const                      word = [&data](std::uint32_t value) {
            for(unsigned i = 0; i != 4; ++i) {
                data.push_back(static_cast<std::uint8_t>((value >> (8U * i)) & 0xFFU));
            }
        };
        word(4);
        word(static_cast<std::uint32_t>(buildId.size()));
        word(3);
        word(0x0055'4E47);
        data.insert(data.end(), buildId.begin(), buildId.end());
        return record(address) + record(data) + ":00000001FF\n";
    }

private:
    // A reset of the core from outside every client, and the boot behind it.
    void resetAndBoot(SimServer::Target& target) {
        // the resets this boot is behind: those up to its own. Held: no client's reset comes between the count and
        // the init's writes (one that comes behind them is one more, and bootBehindReset boots again).
        resetsSeen_ = target.coreResets() + 1U;
        target.resetCore();
        initAfterReset(target, false);
    }

    // The boot behind a reset: the epoch odd, .data copied (the control block as new), the build id into the boot
    // words, the epoch even. `keepListener`: the announced-reset block keeps a host's arming (bootBehindReset).
    void initAfterReset(SimServer::Target& target,
                        bool               keepListener) {
        auto const stale = (target.word(bootWords) + 1U) | 1U;
        target.setWord(bootWords, stale);
        std::array<std::byte, 16>  id{};
        constexpr std::string_view text{"SEGGER RTT"};
        for(std::size_t i = 0; i != text.size(); ++i) { id[i] = static_cast<std::byte>(text[i]); }
        target.setBytes(image_.controlBlock(), id);
        target.setWord(image_.controlBlock() + 16, 1);   // up buffers
        target.setWord(image_.controlBlock() + 20, 0);   // down buffers
        auto const descriptor = image_.descriptor();
        target.setWord(descriptor + nameField, 0);
        target.setWord(descriptor + bufferField, ring);
        target.setWord(descriptor + sizeField, ringSize);
        target.setWord(descriptor + writeOffsetField, 0);
        target.setWord(descriptor + readOffsetField, 0);
        target.setWord(descriptor + flagsField, 0);
        // the announced-reset block as .data leaves it: nobody listens, nothing asked
        target.setWord(image_.announcedBlock(), uc_log::host_rtt::announced_reset::magicValue);
        static_assert(uc_log::host_rtt::announced_reset::armedOffset == 4);
        for(std::uint32_t word = keepListener ? 2 : 1; word != 4; ++word) {
            target.setWord(image_.announcedBlock() + (4 * word), 0);
        }
        auto const ready = stale + 1U;
        target.setWord(bootWords + 12, image_.idWord(0) ^ ready);
        target.setWord(bootWords + 16, image_.idWord(4) ^ ready);
        target.setWord(bootWords, ready);
        counted_ = false;
        ++boots_;
    }

    static constexpr std::uint32_t nameField{0};
    static constexpr std::uint32_t bufferField{4};
    static constexpr std::uint32_t sizeField{8};
    static constexpr std::uint32_t writeOffsetField{12};
    static constexpr std::uint32_t readOffsetField{16};
    static constexpr std::uint32_t flagsField{20};

    // This boot's first record: the count of boots that logged moves once, marked with this boot's epoch; the check
    // word is its complement - with bit 0 flipped by the boot that starts the count (RttEpoch.hpp: countedBoot,
    // keptLogged, restartMark).
    void countThisBoot() {
        auto const epoch  = server_.word(bootWords);
        auto const logged = server_.word(bootWords + 4);
        auto const check  = server_.word(bootWords + 8);
        bool const kept   = check == ~logged || check == (~logged ^ 1U);
        auto const before = kept ? logged : 0U;
        auto const now    = (((before >> 16U) + 1U) << 16U) | (epoch & 0xFFFFU);
        server_.setWord(bootWords + 4, now);
        server_.setWord(bootWords + 8, kept ? ~now : ~now ^ 1U);
        counted_ = true;
    }

    // ":" + the bytes in hex + their checksum (the two's complement of their sum)
    static std::string record(std::vector<std::uint8_t> const& bytes) {
        static constexpr std::string_view digits{"0123456789ABCDEF"};
        std::string                       text{":"};
        unsigned                          sum{};
        for(auto const b : bytes) {
            text += digits[b >> 4U];
            text += digits[b & 0xFU];
            sum += b;
        }
        auto const check = static_cast<std::uint8_t>((0x100U - (sum & 0xFFU)) & 0xFFU);
        text += digits[check >> 4U];
        text += digits[check & 0xFU];
        return text + "\n";
    }

    static bool write(std::filesystem::path const& file,
                      std::string const&           text) {
        std::ofstream out{file, std::ios::binary | std::ios::trunc};
        out << text;
        return static_cast<bool>(out);
    }

    SimServer&    server_;
    Image         image_{};   // which the target runs
    std::uint32_t lines_{};
    std::uint64_t time_{};
    std::uint32_t boots_{};
    bool          counted_{};      // this boot moved the count of boots that logged
    unsigned      resetsSeen_{};   // the core's resets up to this boot's
};

}   // namespace KvasirProbe
