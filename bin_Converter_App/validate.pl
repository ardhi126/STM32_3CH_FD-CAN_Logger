#!/usr/bin/perl
# Independent validator: parse the .BIN with Perl and compare every CSV row.
# usage: perl validate.pl <in.bin> <out.csv>
use strict;
use warnings;

my ($bin, $csv) = @ARGV;
die "usage: $0 <in.bin> <out.csv>\n" unless defined $csv;

open my $bf, '<:raw', $bin or die "$bin: $!";
open my $cf, '<', $csv or die "$csv: $!";
my $hdr = <$cf>;
chomp $hdr;
die "bad header: $hdr\n" unless $hdr eq 'timestamp_us,time_s,bus,id,dlc,brs,rtr,data';

my $n = 0;
my $ts0;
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
    $ts0 //= $ts;
    my $ext = (($id >> 31) & 1) || $id > 0x7FF;
    $id &= $ext ? 0x1FFFFFFF : 0x7FF;
    my $d = $ts - $ts0;
    my $want = sprintf('%d,%d.%06d,%d,0x%0*x,%d,%d,%d,%s',
        $ts, int($d / 1_000_000), $d % 1_000_000, $bus,
        $ext ? 8 : 3, $id, $dlc, ($brs ? 1 : 0), $rtr,
        uc(unpack('H*', substr($data, 0, $dlc))));
    $want =~ tr/A-F/a-f/;

    if ($line ne $want) {
        die "MISMATCH at record $n:\n  csv : $line\n  want: $want\n";
    }
    $n++;
}
my $extra = <$cf>;
die "CSV has extra rows\n" if defined $extra;
print "OK: $n records verified\n";
