#!/bin/bash
# Mechanical style checks for br_stack (see docs/style_guide.md section 12)
# Usage : docs/check_style.sh [dir]   (default: src/br_stack next to this docs folder)
# Prints one count per check, exit 1 if a hard check fails. -v prints the offending files/lines.

VERBOSE=0
if [ "$1" == "-v" ]; then
	VERBOSE=1
	shift
fi

ROOT=${1:-$(dirname "$0")/../src/br_stack}
if [ ! -d "$ROOT" ]; then
	echo "No such directory: $ROOT"
	exit 2
fi

FAIL=0
# vendored front-end libraries are not ours
PRUNE=(-path '*/web/vendor' -prune -o)

CODE=$(find "$ROOT" "${PRUNE[@]}" -type f \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' \) -print | sort)
HDRS=$(find "$ROOT" "${PRUNE[@]}" -type f \( -name '*.hpp' -o -name '*.h' \) -print | sort)
SRCS=$(find "$ROOT" "${PRUNE[@]}" -type f -name '*.cpp' -print | sort)
CMAKES=$(find "$ROOT" "${PRUNE[@]}" -type f -name 'CMakeLists.txt' -print | sort)

# report <name> <count> <hard 1/0> <details>
report(){
	local tag="ok"
	if [ "$2" -gt 0 ]; then
		if [ "$3" -eq 1 ]; then
			tag="FAIL"
			FAIL=1
		else
			tag="warn"
		fi
	fi
	printf "%-34s %6d  %s\n" "$1" "$2" "$tag"
	if [ $VERBOSE -eq 1 ] && [ "$2" -gt 0 ] && [ -n "$4" ]; then
		echo "$4" | head -40 | sed 's/^/    /'
	fi
}

count_lines(){
	if [ -z "$1" ]; then
		echo 0
	else
		echo "$1" | wc -l
	fi
}

# 1. Python files (no Python in our code)
PY=$(find "$ROOT" "${PRUNE[@]}" -type f \( -name '*.py' -o -name 'setup.cfg' \) -print)
report "python files" "$(count_lines "$PY")" 1 "$PY"

# 2. C++ lines indented with spaces (continuation lines of /* */ blocks start with ' *' and are fine)
SPC=""
if [ -n "$CODE" ]; then
	SPC=$(grep -nE '^ {2,}[^ *]' $CODE)
fi
report "space-indented C++ lines" "$(count_lines "$SPC")" 1 "$SPC"

# 3. pragma once
PRAG=""
if [ -n "$HDRS" ]; then
	PRAG=$(grep -l '#pragma once' $HDRS)
fi
report "#pragma once" "$(count_lines "$PRAG")" 1 "$PRAG"

# 4. header guards: first #ifndef/#define pair must match and look like BR_..._HPP / _H
BADG=""
for h in $HDRS; do
	g1=$(grep -m1 -E '^#ifndef ' "$h" | awk '{print $2}')
	g2=$(grep -m1 -E '^#define ' "$h" | awk '{print $2}')
	if [ -z "$g1" ] || [ "$g1" != "$g2" ] || ! [[ "$g1" =~ ^BR_[A-Z0-9_]+_(HPP|H)$ ]] || ! tail -n 3 "$h" | grep -q '^#endif'; then
		BADG+="$h ($g1/$g2)"$'\n'
	fi
done
BADG=$(echo -n "$BADG" | sed '/^$/d')
report "bad header guards" "$(count_lines "$BADG")" 1 "$BADG"

# 5. CRLF line endings
ALLTXT=$(find "$ROOT" "${PRUNE[@]}" -type f \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' -o -name '*.txt' -o -name '*.xml' -o -name '*.yaml' -o -name '*.md' -o -name '*.sh' -o -name '*.lua' -o -name '*.js' -o -name '*.html' -o -name '*.css' \) -print)
CRLF=""
if [ -n "$ALLTXT" ]; then
	CRLF=$(grep -l $'\r' $ALLTXT)
fi
report "CRLF files" "$(count_lines "$CRLF")" 1 "$CRLF"

# 6. Doxygen style comment walls
DOX=""
if [ -n "$CODE" ]; then
	DOX=$(grep -nE '^\s*///|/\*\*|@brief|@param|@return|\\brief|\\param' $CODE)
fi
report "doxygen markers" "$(count_lines "$DOX")" 1 "$DOX"

# 7. non-ASCII characters in code (emoji, fancy quotes, arrows)
NA=""
if [ -n "$CODE" ]; then
	NA=$(grep -nP '[^\x00-\x7F]' $CODE)
fi
report "non-ASCII in C++" "$(count_lines "$NA")" 1 "$NA"

# 8. Python launch files (covered by 1, listed for clarity)
LPY=$(find "$ROOT" "${PRUNE[@]}" -type f -name '*.launch.py' -print)
report "launch.py files" "$(count_lines "$LPY")" 1 "$LPY"

# 9. forbidden CMake flags (CPU doc section 12)
CMF=""
if [ -n "$CMAKES" ]; then
	CMF=$(grep -nE 'set\(\s*CMAKE_(CXX_FLAGS|BUILD_TYPE)' $CMAKES)
fi
report "CMAKE_CXX_FLAGS/BUILD_TYPE sets" "$(count_lines "$CMF")" 1 "$CMF"

# 10. .cpp banner: first line must be a // comment
NOB=""
for s in $SRCS; do
	if ! head -n 1 "$s" | grep -qE '^// '; then
		NOB+="$s"$'\n'
	fi
done
NOB=$(echo -n "$NOB" | sed '/^$/d')
report "cpp files without banner" "$(count_lines "$NOB")" 1 "$NOB"

# 11. README per package
NORD=""
for p in $(find "$ROOT" "${PRUNE[@]}" -name package.xml -print); do
	d=$(dirname "$p")
	if [ ! -f "$d/README.md" ]; then
		NORD+="$d"$'\n'
	fi
done
NORD=$(echo -n "$NORD" | sed '/^$/d')
report "packages without README.md" "$(count_lines "$NORD")" 1 "$NORD"

# 15. comment lines longer than 90 chars (comment tone: short and plain)
LCMT=""
if [ -n "$CODE" ]; then
	LCMT=$(grep -nE '^\s*//.{88,}' $CODE)
fi
report "comment lines over 90 chars" "$(count_lines "$LCMT")" 1 "$LCMT"

# 16. multi-line /* */ blocks longer than the 5-line section banner
MLB=""
for s in $CODE; do
	awk -v F="$s" '/\/\*/ && !/\*\// {start=NR} start && /\*\// {if(NR-start>4) print F":"start; start=0}' "$s"
done > /tmp/check_style_mlb.$$
MLB=$(cat /tmp/check_style_mlb.$$)
rm -f /tmp/check_style_mlb.$$
report "long /* */ comment blocks" "$(count_lines "$MLB")" 1 "$MLB"

# 12. AI-tell words in comments/README (soft)
WORDS=""
if [ -n "$CODE" ]; then
	WORDS=$(grep -niE '//.*\b(robust|seamless(ly)?|comprehensive|leverag(e|es|ing)|elegant(ly)?)\b' $CODE)
fi
report "marketing words in comments" "$(count_lines "$WORDS")" 0 "$WORDS"

# 13. trailing whitespace (soft)
TWS=""
if [ -n "$CODE" ]; then
	TWS=$(grep -nE '[ 	]+$' $CODE $CMAKES)
fi
report "trailing whitespace lines" "$(count_lines "$TWS")" 0 "$TWS"

# 14. very long lines (soft)
LONG=""
if [ -n "$CODE" ]; then
	LONG=$(grep -nE '^.{141,}$' $CODE)
fi
report "lines over 140 chars" "$(count_lines "$LONG")" 0 "$LONG"

if [ $FAIL -ne 0 ]; then
	echo "check_style: FAIL"
	exit 1
fi
echo "check_style: OK"
exit 0
