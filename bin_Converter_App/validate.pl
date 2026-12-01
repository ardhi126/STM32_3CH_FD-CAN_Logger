#!/usr/bin/perl
# Independent validator: parse legacy or compact .BIN files and compare each CSV row.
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
read($bf, my $header, 16);
my $compact = defined($header) && length($header) == 16 &&
              substr($header, 0, 8) eq 'CANLOGV2';
if ($compact) {
    my ($version, $header_len, $reserved) = unpack('v v V', substr($header, 8));
    die "invalid compact header\n"
        unless $version == 2 && $header_len == 16 && $reserved == 0;
} else {
    seek($bf, 0, 0) or die "seek $bin: $!";
}

while (1) {
    my ($ts, $id, $dlc, $bus, $brs, $data, $rtr);
    if ($compact) {
        my $got = read($bf, my $rec, 16);
        last if !defined($got) || $got == 0;
        die "short compact record header ($got bytes) at #$n\n" if $got != 16;
        ($ts, $id, $dlc, $bus, $brs, $rtr) = unpack('Q<VCCCC', $rec);
        die "invalid DLC $dlc at #$n\n" if $dlc > 64;
        my $payload_len = $rtr ? 0 : $dlc;
        my $payload_got = read($bf, $data, $payload_len);
        die "short compact payload at #$n\n"
            if !defined($payload_got) || $payload_got != $payload_len;
    } else {
        my $got = read($bf, my $rec, 80);
        last if !defined($got) || $got == 0;
        die "short record ($got bytes) at #$n\n" if $got != 80;
        ($ts, $id, $dlc, $bus) = unpack('Q<VCC', $rec);
        $brs  = unpack('C', substr($rec, 14, 1));
        $data = substr($rec, 15, 64);
        $rtr  = unpack('C', substr($rec, 79, 1));
    }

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
