#!/bin/bash
# Test RadioReference SOAP API through our web server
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
echo "=== Step 3: Check stderr log ==="
echo "(Check /tmp/p25_output.log for SOAP debug output)"
cat /tmp/p25_output.log 2>/dev/null | tail -40

echo ""
echo "=== Done ==="
