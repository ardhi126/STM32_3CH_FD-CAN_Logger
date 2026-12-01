#!/usr/bin/perl
# Test helper: generate synthetic legacy or compact CAN Logger .BIN captures.
# usage: perl gen_test.pl <num_records> <out.bin> [--compact]
use strict;
use warnings;

my ($n, $out, $format) = @ARGV;
die "usage: $0 <records> <out.bin> [--compact]\n" unless defined $out;
$n //= 1000;
my $compact = defined($format) && $format eq '--compact';
die "unknown format: $format\n" if defined($format) && !$compact;

open my $fh, '>:raw', $out or die "open $out: $!";
print {$fh} "CANLOGV2", pack('v v V', 2, 16, 0) if $compact;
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
    # BRS is only meaningful on CAN FD frames (>8 bytes); vary it so the
    # converter and validators exercise both 0 and 1.
    my $brs = ($dlc > 8 && ($i % 3) == 0) ? 1 : 0;

    my $data = '';
    for my $k (0 .. 63) {
        $seed = ($seed * 1103515245 + 12345) & 0x7FFFFFFF;
        $data .= chr(($seed >> 16) & 0xFF);
    }

    if ($compact) {
        my $payload = $rtr ? '' : substr($data, 0, $dlc);
        print {$fh} pack('Q<V C C C C', $t, $id, $dlc, $bus, $brs, $rtr),
                    $payload;
    } else {
        print {$fh} pack('Q<V C C C', $t, $id, $dlc, $bus, $brs),
                    $data, pack('C', $rtr);
    }
}
close $fh or die "close: $!";
printf "%d %s records -> %s (%d bytes)\n",
       $n, $compact ? 'compact' : 'legacy', $out, -s $out;
