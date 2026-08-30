# Rescue Robot terminal shortcuts. Installed and sourced by .bash_aliases.

remote() {
  if [[ "$#" -eq 1 && "$1" == "mode" ]]; then
    sudo /usr/local/sbin/rescue-terminal remote mode
    return $?
  fi
  echo "用法：remote mode" >&2
  return 2
}

gamepad() {
  if [[ "$#" -eq 1 && "$1" == "mode" ]]; then
    sudo /usr/local/sbin/rescue-terminal gamepad mode
    return $?
  fi
  echo "用法：gamepad mode" >&2
  return 2
}

materials() {
  if [[ "$#" -eq 1 && "$1" == "test" ]]; then
    sudo /usr/local/sbin/rescue-terminal materials test
    return $?
  fi
  echo "用法：materials test" >&2
  return 2
}

chassis() {
  if [[ "$#" -eq 1 && "$1" == "test" ]]; then
    sudo /usr/local/sbin/rescue-terminal chassis test
    return $?
  fi
  echo "用法：chassis test" >&2
  return 2
}

servo() {
  if [[ "$#" -eq 1 && "$1" == "test" ]]; then
    sudo /usr/local/sbin/rescue-terminal servo test
    return $?
  fi
  echo "用法：servo test" >&2
  return 2
}

autonomous() {
  if [[ "$#" -eq 1 && "$1" == "mode" ]]; then
    sudo /usr/local/sbin/rescue-terminal autonomous mode
    return $?
  fi
  echo "用法：autonomous mode" >&2
  return 2
}

open() {
  if [[ "$#" -eq 1 && "$1" == "camera" ]]; then
    sudo /usr/local/sbin/rescue-terminal open camera
    return $?
  fi
  if [[ -x /usr/bin/open ]]; then
    /usr/bin/open "$@"
    return $?
  fi
  if command -v xdg-open >/dev/null 2>&1; then
    xdg-open "$@"
    return $?
  fi
  echo "用法：open camera" >&2
  return 2
}

close() {
  if [[ "$#" -eq 1 && "$1" == "camera" ]]; then
    sudo /usr/local/sbin/rescue-terminal close camera
    return $?
  fi
  echo "用法：close camera" >&2
  return 2
}

stop() {
  if [[ "$#" -eq 1 && "$1" == "all" ]]; then
    sudo /usr/local/sbin/rescue-terminal stop all
    return $?
  fi
  echo "用法：stop all" >&2
  return 2
}

show() {
  if [[ "$#" -eq 1 && "$1" == "status" ]]; then
    sudo /usr/local/sbin/rescue-terminal show status
    return $?
  fi
  if [[ "$#" -eq 1 && "$1" == "logs" ]]; then
    sudo /usr/local/sbin/rescue-terminal show logs
    return $?
  fi
  echo "用法：show status 或 show logs" >&2
  return 2
}

restart() {
  if [[ "$#" -eq 1 && "$1" == "gateway" ]]; then
    sudo /usr/local/sbin/rescue-terminal restart gateway
    return $?
  fi
  echo "用法：restart gateway" >&2
  return 2
}

rescue() {
  sudo /usr/local/sbin/rescue-terminal "$@"
}
