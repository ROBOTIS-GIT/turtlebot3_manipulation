# /etc/profile.d/ee484-banner.sh
# EE484 TurtleBot3 login banner with last-login info (SSH sessions only)

case "$-" in *i*) ;; *) return 0 2>/dev/null || exit 0 ;; esac
[ -n "$SSH_CONNECTION" ] || return 0 2>/dev/null || exit 0

cat <<'BANNER'
+---------------------------------------------------------------------------+
|   ########  ########  ##    ##   ######   ##    ##                        |
|   ##        ##        ##    ##  ##    ##  ##    ##                        |
|   ##        ##        ##    ##  ##    ##  ##    ##                        |
|   ######    ######    ########   ######   ########                        |
|   ##        ##              ##  ##    ##        ##                        |
|   ##        ##              ##  ##    ##        ##                        |
|   ########  ########        ##   ######         ##                        |
|                                                                           |
|                   o========o        T U R T L E B O T 3                   |
|                  //         \                                             |
|                 //          [=<     Course   : EE484                      |
|        ___  ___//___                Platform : TurtleBot3 OpenManipulator |
|       (LDS) | base  |               Stack    : ROS 2 Jazzy                |
|    .--+---+-+-------+-------.                                             |
|    |========================|       !! CAUTION !!                         |
|    |  [ R-Pi5 ]  [ OpenCR ] |       Keep the wheels off the ground        |
|    |========================|       unless you intend for it to move.     |
|   (@)======================(@)                                            |
|    '------------------------'                                             |
|                                                                           |
BANNER

# Previous session for this user (line 1 of `last` is the current one)
_ee484_prev=$(last -i -w --time-format iso -n 2 "$USER" 2>/dev/null | awk 'NR==2 && $1!="" && $1!="wtmp" {print $3, $4}')
if [ -n "$_ee484_prev" ]; then
    _ee484_ip=${_ee484_prev%% *}
    _ee484_t=$(date -d "${_ee484_prev#* }" '+%a %b %e %Y  %H:%M:%S %Z' 2>/dev/null)
    _ee484_line="Last login : $_ee484_t  from $_ee484_ip"
else
    _ee484_line="Last login : none on record"
fi
printf '|   %-72s|\n' "$_ee484_line"

# Loud warning block when Ubuntu flags that a reboot is needed
if [ -f /var/run/reboot-required ]; then
    _ee484_r=""; _ee484_n=""
    if [ -t 1 ] && [ "$(tput colors 2>/dev/null || echo 0)" -ge 8 ]; then
        _ee484_r=$(tput bold; tput setaf 1); _ee484_n=$(tput sgr0)
    fi
    _ee484_bar="########################################################################"
    _ee484_row() { printf '|   %s##  %-66s##%s|\n' "$_ee484_r" "$1" "$_ee484_n"; }
    _ee484_title="*** SYSTEM RESTART REQUIRED ***"
    _ee484_pad=$(( (66 - ${#_ee484_title}) / 2 ))

    printf '|%75s|\n' ""
    printf '|   %s%s%s|\n' "$_ee484_r" "$_ee484_bar" "$_ee484_n"
    _ee484_row "$(printf '%*s%s' "$_ee484_pad" "" "$_ee484_title")"
    _ee484_row ""
    if [ -s /var/run/reboot-required.pkgs ]; then
        _ee484_cnt=$(sort -u /var/run/reboot-required.pkgs | wc -l)
        _ee484_pk=$(sort -u /var/run/reboot-required.pkgs | paste -sd, - | sed 's/,/, /g')
        _ee484_pk="Updated ($_ee484_cnt): $_ee484_pk"
        [ ${#_ee484_pk} -gt 66 ] && _ee484_pk="$(printf '%s' "$_ee484_pk" | cut -c1-63)..."
        _ee484_row "$_ee484_pk"
    fi
    _ee484_row "Save your work, then run:  sudo reboot"
    printf '|   %s%s%s|\n' "$_ee484_r" "$_ee484_bar" "$_ee484_n"
    unset -f _ee484_row
    unset _ee484_r _ee484_n _ee484_bar _ee484_title _ee484_pad _ee484_cnt _ee484_pk
fi

printf '+%s+\n' "---------------------------------------------------------------------------"
unset _ee484_prev _ee484_ip _ee484_t _ee484_line
