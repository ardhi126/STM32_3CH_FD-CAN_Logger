#!/usr/bin/perl
# Independent validator: parse the .BIN with Perl and compare every native CSV row.
# usage: perl validate.pl <in.bin> <out.csv>
use strict;
use warnings;

my ($bin, $csv) = @ARGV;
die "usage: $0 <in.bin> <out.csv>\n" unless defined $csv;

open my $bf, '<:raw', $bin or die "$bin: $!";
open my $cf, '<', $csv or die "$csv: $!";
my $hdr = <$cf>;
chomp $hdr;
die "bad header: $hdr\n"
    unless $hdr eq 'Time Stamp,ID,Extended,Dir,Bus,LEN,D1,D2,D3,D4,D5,D6,D7,D8';

my $n = 0;
while (1) {
    my $got = read($bf, my $rec, 80);
    last if !defined $got || $got == 0;
    die "short record ($got bytes) at #$n\n" if $got != 80;

    my ($ts, $id, $dlc, $bus) = unpack('Q<VCC', $rec);
    my $brs  = unpack('C', substr($rec, 14, 1));
    my $data = substr($rec, 15, 64);
    my $rtr  = unpack('C', substr($rec, 79, 1));

    my $line = <$cf>;
    die "CSV ended at record $n\n" unless defined $line;
    chomp $line;

    $dlc = 64 if $dlc > 64;
    my $ext = (($id >> 31) & 1) || $id > 0x7FF;
    $id &= $ext ? 0x1FFFFFFF : 0x7FF;
    my $csv_dlc = $rtr ? 0 : $dlc;
    my @columns = (
        $ts,
        sprintf('%08X', $id),
        $ext ? 'true' : 'false',
        'Rx',
        $bus,
        $csv_dlc,
    );
    for my $i (0 .. ($csv_dlc > 8 ? $csv_dlc : 8) - 1) {
        push @columns, $i < $csv_dlc
            ? sprintf('%02X', ord(substr($data, $i, 1)))
            : '00';
    }
    if (!$rtr && $csv_dlc > 0 && ($csv_dlc > 8 || $brs)) {
        push @columns, $brs ? 'FD+BRS' : 'FD';
    }
    my $want = join(',', @columns) . ",\n";
    $line .= "\n";

    if ($line ne $want) {
        die "MISMATCH at record $n:\n  csv : $line\n  want: $want\n";
    }
    $n++;
}
my $extra = <$cf>;
die "CSV has extra rows\n" if defined $extra;
print "OK: $n records verified\n";
