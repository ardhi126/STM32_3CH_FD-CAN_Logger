#!/usr/bin/perl
# Test helper: generate synthetic legacy, compact v2 or compact v3 captures.
# usage: perl gen_test.pl <num_records> <out.bin> [--compact|--compact-v3]
use strict;
use warnings;

my ($n, $out, $format) = @ARGV;
die "usage: $0 <records> <out.bin> [--compact]\n" unless defined $out;
$n //= 1000;
my $compact_v2 = defined($format) && $format eq '--compact';
my $compact_v3 = defined($format) && $format eq '--compact-v3';
my $compact = $compact_v2 || $compact_v3;
die "unknown format: $format\n" if defined($format) && !$compact;

open my $fh, '>:raw', $out or die "open $out: $!";
if ($compact) {
    my $version = $compact_v3 ? 3 : 2;
    print {$fh} "CANLOGV$version", pack('v v V', $version, 16, 0);
}
my $t = 1_700_000_000_000_000;      # pseudo-us
my $seed = 0x1234;
for my $i (0 .. $n - 1) {
    $t += 100 + ($i % 500);
    # mix of standard (<=0x7FF) and extended IDs (bit31 set, as some stacks do)
    my $id = ($i % 4 == 0) ? (0x8000_0000 | (0x18DAF100 + ($i % 16)))
          : ($i % 4 == 1) ? (0x18DAF100 + ($i % 16))     # extended, no flag
          :                 (0x100 + ($i % 0x700));      # standard
    my $dlc = (0, 1, 2, 4, 8, 12, 16, 24, 32, 48, 64)[$i % 11];
    my $bus = 1 + ($i % 3);
    my $rtr = ($i % 97 == 0) ? 1 : 0;
    my $fd = $dlc > 8 || ($dlc == 8 && ($i % 2) == 0);
    $fd = 0 if $compact_v3 && $i == 21; # malformed classic DLC exercises clamp
    my $record_t = ($compact_v3 && $i == 1) ? $t - 102 : $t;
    # BRS is only meaningful on CAN FD frames (>8 bytes); vary it so the
    # converter and validators exercise both 0 and 1.
    my $brs = ($fd && $dlc > 8 && ($i % 3) == 0) ? 1 : 0;

    my $data = '';
    for my $k (0 .. 63) {
        $seed = ($seed * 1103515245 + 12345) & 0x7FFFFFFF;
        $data .= chr(($seed >> 16) & 0xFF);
    }

    if ($compact) {
        my $payload = $rtr ? '' : substr($data, 0, $dlc);
        my $flags = $rtr | ($compact_v3 && $fd ? 2 : 0);
        print {$fh} pack('Q<V C C C C', $record_t, $id, $dlc, $bus, $brs, $flags),
                    $payload;
    } else {
        print {$fh} pack('Q<V C C C', $record_t, $id, $dlc, $bus, $brs),
                    $data, pack('C', $rtr);
    }
}
close $fh or die "close: $!";
printf "%d %s records -> %s (%d bytes)\n",
       $n, $compact ? 'compact' : 'legacy', $out, -s $out;
