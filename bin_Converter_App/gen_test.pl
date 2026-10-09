#!/usr/bin/perl
# Test helper: generate a synthetic CAN Logger .BIN with the 80-byte record layout.
# usage: perl gen_test.pl <num_records> <out.bin>
use strict;
use warnings;

my ($n, $out) = @ARGV;
die "usage: $0 <records> <out.bin>\n" unless defined $out;
$n //= 1000;

open my $fh, '>:raw', $out or die "open $out: $!";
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

    print {$fh} pack('Q<VC C C', $t, $id, $dlc, $bus, $brs), $data, pack('C', $rtr);
}
close $fh or die "close: $!";
printf "%d records -> %s (%d bytes)\n", $n, $out, -s $out;
