#!/usr/bin/perl
# Independent ASC validator: re-parse a canlog2csv .asc file with the same
# token rules SavvyCAN (loadCanalyzerASC) and python-can (ASCReader) use and
# compare every frame against the source .BIN.
# usage: perl validate_asc.pl <in.bin> <out.asc> [--raw-time] [--fd] [--brs]
use strict;
use warnings;

my ($bin, $asc) = @ARGV;
shift @ARGV; shift @ARGV;
my ($raw, $force_fd, $brs) = (0, 0, 0);
for (@ARGV) {
    $raw = 1 if $_ eq '--raw-time';
    $force_fd = 1 if $_ eq '--fd';
    $brs = 1 if $_ eq '--brs';
}
die "usage: $0 <in.bin> <out.asc> [--raw-time] [--fd] [--brs]\n" unless defined $asc;

sub len2dlc { my $l = shift; return $l if $l <= 8; return 9 if $l <= 12;
             return 10 if $l <= 16; return 11 if $l <= 20; return 12 if $l <= 24;
             return 13 if $l <= 32; return 14 if $l <= 48; return 15; }

open my $bf, '<:raw', $bin or die "$bin: $!";
open my $af, '<', $asc or die "$asc: $!";

# ---- header (SavvyCAN: line 1 must start with 'date', line 2 with 'base',
#      header ends at the '//' comment line) ----
my $l1 = <$af>; my $l2 = <$af>; my $l3 = <$af>; my $l4 = <$af>;
chomp($l1, $l2, $l3, $l4);
die "line1 not a date line: $l1\n" unless $l1 =~ /^date\s/;
die "line2 not a base line: $l2\n"   unless $l2 =~ /^base\s+(hex|dec)/;
die "line4 not a comment: $l4\n"     unless $l4 =~ m{^//};
print "header ok:\n  $l1\n  $l2\n  $l3\n  $l4\n";

# python-can ASC_MESSAGE_REGEX equivalent
my $msg_re = qr/^\d+\.\d+\s+(\d+\s+(\w+\s+(Tx|Rx)|ErrorFrame)|CANFD)/;

my ($n, $ts0) = (0, undef);
read($bf, my $header, 16);
my $compact = defined($header) && length($header) == 16 &&
              substr($header, 0, 7) eq 'CANLOGV' &&
              (substr($header, 7, 1) eq '2' || substr($header, 7, 1) eq '3');
my $compact_version = $compact ? substr($header, 7, 1) : 0;
if ($compact) {
    my ($version, $header_len, $reserved) = unpack('v v V', substr($header, 8));
    die "invalid compact header\n"
        unless $version == $compact_version && $header_len == 16 && $reserved == 0;
} else {
    seek($bf, 0, 0) or die "seek $bin: $!";
}

while (1) {
    my ($ts, $id, $dlc, $bus, $rbrs, $data, $rtr, $is_fd);
    if ($compact) {
        my $got = read($bf, my $rec, 16);
        last if !defined($got) || $got == 0;
        die "short compact record header ($got bytes) at #$n\n" if $got != 16;
        my $flags;
        ($ts, $id, $dlc, $bus, $rbrs, $flags) = unpack('Q<VCCCC', $rec);
        $rtr = $compact_version == 3 ? ($flags & 1) : $flags;
        $is_fd = $compact_version == 3 ? (($flags & 2) != 0) : undef;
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
        $rbrs = unpack('C', substr($rec, 14, 1));
        $data = substr($rec, 15, 64);
        $rtr  = unpack('C', substr($rec, 79, 1));
        $is_fd = undef;
    }
    $dlc = 64 if $dlc > 64;
    $ts0 //= $ts;

    my $line = <$af>;
    die "ASC ended at record $n\n" unless defined $line;
    chomp $line;
    my $s = $line;
    $s =~ s/^\s+//;
    die "ASC line $n rejected by python-can regex: '$line'\n" unless $s =~ $msg_re;

    my @t = split /\s+/, $s;
    die "ASC line $n: 'Begin' lines not expected\n" if $t[0] eq 'Begin';

    # expected values
    my $ext = (($id >> 31) & 1) || $id > 0x7FF;
    my $want_id = sprintf($ext ? '%08x' : '%03x', $ext ? ($id & 0x1FFFFFFF) : ($id & 0x7FF));
    $want_id .= 'x' if $ext;
    my $dt = $raw ? $ts : ($ts >= $ts0 ? $ts - $ts0 : 0);
    my $want_time = sprintf('%d.%06d', int($dt / 1_000_000), $dt % 1_000_000);

    my $want_brs = ($brs || $rbrs) ? 1 : 0;
    $dlc = 8 if $compact_version == 3 && defined($is_fd) &&
                !$is_fd && !$rtr && $dlc > 8;
    my $want_fd = !$rtr && $dlc > 0 &&
                  ($force_fd || (defined($is_fd) ? $is_fd : ($dlc > 8 || $rbrs)));
    my (@want, $kind);

    if ($want_fd) {
        $kind = 'FD';
        # <time> CANFD <ch> Rx <id> <brs> <esi> <dlc> <len> <bytes...> 8 trailer fields
        die "ASC line $n: expected 2+2+1+1+1+$dlc+8 tokens, got " . (scalar @t - 1)
            if @t != 2 + 1 + 1 + 1 + 1 + 1 + 1 + 1 + $dlc + 8 + 0;
        # t: 0=time 1=CANFD 2=ch 3=dir 4=id 5=brs 6=esi 7=dlc 8=len 9..=data
        die "line $n: channel $t[2] != bus $bus\n" unless $t[2] == $bus;
        die "line $n: dir $t[3] != Rx\n" unless $t[3] eq 'Rx';
        die "line $n: id $t[4] != $want_id\n" unless lc($t[4]) eq lc($want_id);
        die "line $n: brs '$t[5]'\n" unless $t[5] =~ /^[01]$/;
        die "line $n: brs mismatch ($t[5] != $want_brs)\n" if ($t[5] == 1) != ($want_brs ? 1 : 0);
        die "line $n: esi '$t[6]'\n" unless $t[6] =~ /^[01]$/;
        die "line $n: dlc code $t[7] != " . sprintf('%x', len2dlc($dlc)) . "\n"
            unless lc($t[7]) eq sprintf('%x', len2dlc($dlc));
        die "line $n: len $t[8] != $dlc\n" unless $t[8] == $dlc;
        for my $i (0 .. $dlc - 1) {
            my $w = sprintf('%02X', ord(substr($data, $i, 1)));
            die sprintf("line $n: data[%d] %s != %s\n", $i, uc($t[9 + $i]), $w)
                unless uc($t[9 + $i]) eq $w;
        }
        # trailer: duration length flags crc 4x timing
        my @tr = @t[9 + $dlc .. 16 + $dlc];
        my $want_flags = 0x1000 | ($want_brs ? 0x2000 : 0);
        die "line $n: trailer @tr\n"
            unless defined $tr[2] && $tr[2] =~ /^[0-9A-Fa-f]+$/ && hex($tr[2]) == $want_flags;
    }
    elsif ($rtr) {
        $kind = 'RTR';
        # <time> <ch> <id> Rx r 0   (DLC forced to 0 so SavvyCAN finds no data)
        die "line $n: RTR line '@t' wrong token count\n" unless @t == 6;
        die "line $n: channel $t[1] != bus $bus\n" unless $t[1] == $bus;
        die "line $n: id $t[2] != $want_id\n" unless lc($t[2]) eq lc($want_id);
        die "line $n: dir $t[3]\n" unless $t[3] eq 'Rx';
        die "line $n: kind $t[4]\n" unless $t[4] eq 'r';
        die "line $n: dlc $t[5] (must be 0)\n" unless $t[5] eq '0';
    }
    else {
        $kind = 'CAN';
        # <time> <ch> <id> Rx d <dlc> <bytes...>
        my $ntok = 6 + $dlc;
        die "line $n: expected $ntok tokens, got " . scalar(@t) . " : '@t'\n"
            unless @t == $ntok || ($dlc == 0 && @t == 6);
        die "line $n: channel $t[1] != bus $bus\n" unless $t[1] == $bus;
        die "line $n: id $t[2] != $want_id\n" unless lc($t[2]) eq lc($want_id);
        die "line $n: dir $t[3]\n" unless $t[3] eq 'Rx';
        die "line $n: kind $t[4]\n" unless $t[4] eq 'd';
        die "line $n: dlc $t[5] != $dlc\n" unless $t[5] == $dlc;
        die "line $n: classic dlc > 8\n" if $t[5] > 8;
        for my $i (0 .. $dlc - 1) {
            my $w = sprintf('%02X', ord(substr($data, $i, 1)));
            die sprintf("line $n: data[%d] %s != %s\n", $i, uc($t[6 + $i]), $w)
                unless uc($t[6 + $i]) eq $w;
        }
    }

    die "line $n: time $t[0] != $want_time\n" unless $t[0] eq $want_time;
    $n++;
}
my $extra = <$af>;
die "ASC has extra lines\n" if defined $extra && $extra !~ /^\s*$/;
print "OK: $n ASC frames verified against " . (-s $bin) . " byte capture\n";
