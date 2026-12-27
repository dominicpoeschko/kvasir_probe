// probe_sim's command line (host/kvasir_probe/sim/ProbeSimOptions.hpp): what it takes, and what it refuses.
#include <array>
#include <chrono>
#include <cstddef>
#include <initializer_list>
#include <kvasir_probe/sim/ProbeSimOptions.hpp>
#include <optional>
#include <string>
#include <test_harness.hpp>
#include <vector>

namespace {

using Kvasir::Test::test;
using KvasirProbe::ProbeSimOptions;

std::optional<ProbeSimOptions> parse(std::initializer_list<char const*> arguments) {
    std::vector<char const*> line{"probe_sim"};
    line.insert(line.end(), arguments.begin(), arguments.end());
    return KvasirProbe::parseProbeSimOptions(line);
}

void ports() {
    test("the ports: the probe's own without options; --port N takes N and the one above it");
    auto const plain = parse({});
    CHECK(plain && plain->control == 15373 && plain->stream == 15374 && !plain->pair
          && !plain->flash && !plain->flashChip && !plain->failStage);
    auto const pair = parse({"--port", "0", "--any", "--ports-file", "f"});
    CHECK(pair && pair->control == 0 && pair->pair && pair->any && pair->portsFile == "f");
    CHECK(!parse({"--port", "65535"}).has_value());   // no port above it
    CHECK(!parse({"--control-port", "65536"}).has_value());
    CHECK(!parse({"--control-port"}).has_value());   // no value
    CHECK(!parse({"--lines", "x"}).has_value());
    CHECK(!parse({"--nothing", "1"}).has_value());

    test("CMSIS-DAP over TCP: not served without --dap-port; 0 is any free port");
    CHECK(plain && !plain->dapPort);
    auto const dap = parse({"--dap-port", "0"});
    CHECK(dap && dap->dapPort == std::uint16_t{0});
    auto const fixed = parse({"--dap-port", "4441"});
    CHECK(fixed && fixed->dapPort == std::uint16_t{4441});
    CHECK(!parse({"--dap-port", "65536"}).has_value());
    CHECK(!parse({"--dap-port"}).has_value());

    test("the firmware's period: 100 ms without --period-ms, its milliseconds with it");
    CHECK(plain && plain->period == std::chrono::milliseconds{100});
    auto const slow = parse({"--firmware", "d", "--period-ms", "2500"});
    CHECK(slow && slow->period == std::chrono::seconds{2} + std::chrono::milliseconds{500});
    CHECK(!parse({"--period-ms", "-1"}).has_value());

    test("--logged-file: none without it, its file with it, only with a firmware that logs");
    CHECK(plain && plain->loggedFile.empty());
    auto const counted = parse({"--logged-file", "n", "--firmware", "d"});
    CHECK(counted && counted->loggedFile == "n" && counted->firmware == "d");
    CHECK(!parse({"--logged-file", "n"}).has_value());
    CHECK(!parse({"--firmware", "d", "--logged-file"}).has_value());

    test("--steered: off without it, on with it");
    CHECK(plain && !plain->steered);
    auto const steered = parse({"--steered", "--port", "0"});
    CHECK(steered && steered->steered && steered->control == 0);

    test("--announce: off without it, on with it, only where the target boots (--boot-every)");
    CHECK(plain && !plain->announce);
    auto const announced = parse({"--firmware", "d", "--boot-every", "300", "--announce"});
    CHECK(announced && announced->announce && announced->bootEvery == 300U);
    CHECK(!parse({"--firmware", "d", "--announce"}).has_value());

    test(
      "--banner N: a boot's lines before it waits for a listener - of a tour that announces, fewer "
      "than the boot's");
    CHECK(announced && announced->banner == 0U);
    auto const banner
      = parse({"--firmware", "d", "--boot-every", "20", "--announce", "--banner", "19"});
    CHECK(banner && banner->banner == 19U);
    CHECK(!parse({"--firmware", "d", "--boot-every", "20", "--announce", "--banner", "20"})
             .has_value());
    CHECK(!parse({"--firmware", "d", "--boot-every", "20", "--banner", "5"}).has_value());
    CHECK(!parse({"--firmware", "d", "--boot-every", "20", "--announce", "--banner"}).has_value());

    test("--boots-unread: a boot's reset does not wait for a reader - only where the target boots");
    CHECK(plain && !plain->bootsUnread && announced && !announced->bootsUnread);
    auto const unread = parse({"--firmware", "d", "--boot-every", "20", "--boots-unread"});
    CHECK(unread && unread->bootsUnread && unread->bootEvery == 20U);
    CHECK(!parse({"--firmware", "d", "--boots-unread"}).has_value());
}

void flash() {
    test(
      "--flash, --flash-chip, --fail-stage and --cut-at-write-call: an id of six hex digits, a "
      "call from 1, only "
      "with --flash, in any order");
    auto const flash = parse({"--flash"});
    CHECK(flash && flash->flash && !flash->flashChip && !flash->failStage);
    auto const chip = parse({"--flash", "--flash-chip", "ef4016"});
    CHECK(chip && chip->flash && chip->flashChip == std::array<std::uint8_t, 3>{0xEF, 0x40, 0x16});
    auto const before
      = parse({"--fail-stage", "--flash-chip", "C84015", "--flash", "--firmware", "d"});
    CHECK(before && before->flash && before->failStage && before->firmware == "d"
          && before->flashChip == std::array<std::uint8_t, 3>{0xC8, 0x40, 0x15});
    CHECK(!parse({"--fail-stage"}).has_value());                       // no flash to fail
    CHECK(!parse({"--flash-chip", "ef4016"}).has_value());             // no flash chip
    CHECK(!parse({"--flash", "--flash-chip", "ef401"}).has_value());   // five digits
    CHECK(!parse({"--flash", "--flash-chip", "ef40166"}).has_value());
    CHECK(!parse({"--flash", "--flash-chip", "ef40g6"}).has_value());
    CHECK(!parse({"--flash", "--flash-chip"}).has_value());
    auto const id = parse({"--flash", "--chip-id", "1334562912345678"});
    CHECK(id && id->chipId == 0x1334'5629'1234'5678U);
    CHECK(flash && !flash->chipId);
    CHECK(!parse({"--chip-id", "1334562912345678"}).has_value());               // no chip
    CHECK(!parse({"--flash", "--chip-id", "133456291234567"}).has_value());     // fifteen digits
    CHECK(!parse({"--flash", "--chip-id", "13345629123456789"}).has_value());   // seventeen
    CHECK(!parse({"--flash", "--chip-id", "0x34562912345678"}).has_value());
    auto const cut = parse({"--cut-at-write-call", "7", "--flash"});
    CHECK(cut && cut->flash && cut->cutAtWriteCall == 7U);
    CHECK(flash && !flash->cutAtWriteCall);
    CHECK(!parse({"--cut-at-write-call", "7"}).has_value());              // no flash to cut
    CHECK(!parse({"--flash", "--cut-at-write-call", "0"}).has_value());   // calls count from 1
    auto const file = parse({"--flash", "--cut-flash-file", "f", "--cut-at-write-call", "3"});
    CHECK(file && file->cutFlashFile == "f" && file->cutAtWriteCall == 3U);
    CHECK(!parse({"--flash", "--cut-flash-file", "f"}).has_value());   // no cut

    test("--build-at-write-call: a call from 1, only with --flash and a firmware to build");
    auto const built = parse({"--build-at-write-call", "1", "--flash", "--firmware", "d"});
    CHECK(built && built->buildAtWriteCall == 1U && !built->cutAtWriteCall);
    CHECK(flash && !flash->buildAtWriteCall);
    CHECK(!parse({"--flash", "--build-at-write-call", "1"}).has_value());
    CHECK(!parse({"--firmware", "d", "--build-at-write-call", "1"}).has_value());
    CHECK(!parse({"--flash", "--firmware", "d", "--build-at-write-call", "0"}).has_value());
}

void product() {
    test(
      "the probe as a product: its settings' file, the first build, the trial, the update knobs, "
      "an image to write - beside --flash and the target's firmware, in any order");
    auto const plain = parse({});
    CHECK(plain && plain->settings.empty() && plain->build.empty()
          && plain->trial == std::chrono::milliseconds{60'000} && !plain->updateDead
          && !plain->loseCommitReply && plain->makeImage.empty() && plain->imageBytes == 0U);
    auto const all = parse({"--update-dead",
                            "--settings",
                            "s",
                            "--flash",
                            "--build",
                            "b",
                            "--trial-ms",
                            "250",
                            "--fail-stage",
                            "--lose-commit-reply",
                            "--firmware",
                            "d"});
    CHECK(all && all->updateDead && all->loseCommitReply && all->settings == "s"
          && all->build == "b" && all->trial == std::chrono::milliseconds{250} && all->flash
          && all->failStage && all->firmware == "d");
    auto const image = parse({"--make-image", "i", "--image-bytes", "100"});
    CHECK(image && image->makeImage == "i" && image->imageBytes == 100U);
    // the stamp fills the image's field at most, and is never empty
    CHECK(
      parse({"--build", std::string(KvasirProbe::SimSlot::buildBytes, 'x').c_str()}).has_value());
    CHECK(!parse({"--build", std::string(KvasirProbe::SimSlot::buildBytes + 1, 'x').c_str()})
             .has_value());
    CHECK(!parse({"--build", ""}).has_value());
    // an image fits the simulated slot
    auto const most = std::to_string(KvasirProbe::SimSlot::capacityBytes);
    auto const over = std::to_string(KvasirProbe::SimSlot::capacityBytes + 1U);
    CHECK(parse({"--image-bytes", most.c_str()}).has_value());
    CHECK(!parse({"--image-bytes", over.c_str()}).has_value());
    CHECK(!parse({"--trial-ms", "x"}).has_value());
    CHECK(!parse({"--settings"}).has_value());
}

void selfServices() {
    test("the search's and the page's ports, the debug key's file: none of them without options");
    auto const plain = parse({});
    CHECK(plain && !plain->discoveryPort && !plain->pagePort && plain->debugKeyFile.empty());
    auto const all
      = parse({"--discovery-port", "0", "--page-port", "8080", "--debug-key-file", "k", "--flash"});
    CHECK(all && all->discoveryPort == 0U && all->pagePort == 8080U && all->debugKeyFile == "k"
          && all->flash);
    CHECK(parse({"--discovery-port", "65535"}).has_value());
    CHECK(!parse({"--discovery-port", "65536"}).has_value());
    CHECK(!parse({"--page-port", "65536"}).has_value());
    CHECK(!parse({"--page-port", "x"}).has_value());
    CHECK(!parse({"--debug-key-file"}).has_value());   // no value
}

}   // namespace

int main() {
    ports();
    flash();
    product();
    selfServices();
    return Kvasir::Test::report();
}
