#!/bin/bash
# Extended RadioReference API test
BASE="http://localhost:9090"

echo "=== Step 1: Login ==="
LOGIN=$(curl -s -X POST "$BASE/api/rr/login" \
  -H "Content-Type: application/json" \
  -d "{\"username\":\"${RR_USER:-your_username}\",\"password\":\"${RR_PASS:-your_password}\"}")
echo "Login response: $LOGIN"

echo ""
echo "=== Step 2: Zip Lookup (13126) ==="
ZIP=$(curl -s "$BASE/api/rr/zip?code=13126")
echo "Zip response: $ZIP"

echo ""
echo "=== Step 3: Systems Lookup (county 1862) ==="
SYS=$(curl -s "$BASE/api/rr/systems?county_id=1862")
echo "Systems response: $SYS"

echo ""
echo "=== Step 4: Debug Log ==="
cat /tmp/p25_output.log 2>/dev/null | tail -50

echo ""
echo "=== Done ==="
