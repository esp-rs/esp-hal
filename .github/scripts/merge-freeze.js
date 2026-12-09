// Merge freeze: `gate` enforces it, `recordExemptMerge` notes what slipped
// through, `reportDuplicateFreeze` flags a freeze issue nobody closed.
//
// The state is an open issue labelled `merge-freeze`, opened and closed by
// hand. While it is open, merges into `main` are rejected unless the pull
// request carries `merge-freeze-exempt`.

// We only ever hold merging into `main`, so the freeze is not configurable.
// This can be customized in future if we want to freeze other branches.
const FROZEN_BRANCH = "main";

const FREEZE_LABEL = "merge-freeze";
const EXEMPT_LABEL = "merge-freeze-exempt";
const NOTICE_MARKER = "<!-- merge-freeze-notice -->";
const DUPLICATE_MARKER = "<!-- merge-freeze-duplicate -->";
const auditMarker = (prNumber) => `<!-- merge-freeze-audit:${prNumber} -->`;

// The gate is required for every merge, so a transient API error would block all
// merging. Retry before giving up. A failure still fails closed.
async function withRetries({ core, attempts = 3, delayMs = 2000 }, action) {
  for (let attempt = 1; ; attempt += 1) {
    try {
      return await action();
    } catch (error) {
      // A 404 or a 422 will not become a different answer on the second ask.
      const permanent =
        error.status >= 400 && error.status < 500 && error.status !== 429;
      if (permanent || attempt >= attempts) throw error;

      core.warning(
        `${error.message} - retrying (attempt ${attempt} of ${attempts}).`,
      );
      await new Promise((resolve) => setTimeout(resolve, delayMs * attempt));
    }
  }
}

// Every freeze gets its own issue, so the newest open one is the current
// freeze. An older one still open is a duplicate nobody closed: the freeze is
// active either way, but records and notices must not land on it. Pull
// requests are dropped because the API lists them alongside issues, and one
// carrying the label must not freeze anything.
async function findFreezeIssue({ github, context }) {
  const { owner, repo } = context.repo;
  const issues = await github.paginate(github.rest.issues.listForRepo, {
    owner,
    repo,
    state: "open",
    labels: FREEZE_LABEL,
    sort: "created",
    direction: "desc",
    per_page: 100,
  });

  const [issue = null, ...duplicates] = issues.filter(
    (issue) => !issue.pull_request,
  );
  return { issue, duplicates };
}

function duplicatesMessage(issue, duplicates) {
  const one = duplicates.length === 1;
  const numbers = duplicates.map((duplicate) => `#${duplicate.number}`).join(", ");
  return `${numbers} ${one ? "is" : "are"} still open with \`${FREEZE_LABEL}\`. #${issue.number} is the newest and holds the freeze, so close the older ${one ? "one" : "ones"}.`;
}

async function upsertComment({
  github,
  context,
  core,
  issueNumber,
  marker,
  body,
  updateOnly = false,
}) {
  const { owner, repo } = context.repo;

  try {
    const comments = await github.paginate(github.rest.issues.listComments, {
      owner,
      repo,
      issue_number: issueNumber,
      per_page: 100,
    });
    const existing = comments.find((comment) =>
      String(comment.body || "").includes(marker),
    );

    if (existing) {
      await github.rest.issues.updateComment({
        owner,
        repo,
        comment_id: existing.id,
        body: `${marker}\n${body}`,
      });
    } else if (!updateOnly) {
      await github.rest.issues.createComment({
        owner,
        repo,
        issue_number: issueNumber,
        body: `${marker}\n${body}`,
      });
    }
  } catch (error) {
    core.warning(`Could not comment on #${issueNumber}: ${error.message}`);
  }
}

// A merge group can batch several pull requests, and its ref names only one of
// them, so walk the commits the group adds on top of the base as well.
async function pullRequestNumbersFromMergeGroup({ github, context, core }) {
  const { owner, repo } = context.repo;
  const mergeGroup = (context.payload || {}).merge_group;
  if (!mergeGroup) return [];

  const numbers = new Set();

  // `gh-readonly-queue/main/pr-1234-<sha>`.
  const fromRef = String(mergeGroup.head_ref || "").match(/\/pr-(\d+)-/);
  if (fromRef) numbers.add(Number(fromRef[1]));

  if (mergeGroup.base_sha && mergeGroup.head_sha) {
    try {
      const { data } = await withRetries({ core }, () =>
        github.rest.repos.compareCommitsWithBasehead({
          owner,
          repo,
          basehead: `${mergeGroup.base_sha}...${mergeGroup.head_sha}`,
        }),
      );

      for (const commit of data.commits || []) {
        // Only the `(#1234)` suffix of a merge or squash subject: a bare
        // `#1234` anywhere else is as likely to be an issue reference.
        const subject = String(commit.commit.message || "").split("\n")[0];
        const suffix = subject.match(/\(#(\d+)\)\s*$/);
        if (suffix) numbers.add(Number(suffix[1]));
      }
    } catch (error) {
      core.warning(
        `Could not list the commits of this merge queue entry: ${error.message}`,
      );
    }
  }

  return [...numbers].sort((a, b) => a - b);
}

async function gate({ github, context, core }) {
  const { owner, repo } = context.repo;
  let issue;
  let duplicates;

  try {
    ({ issue, duplicates } = await withRetries({ core }, () =>
      findFreezeIssue({ github, context }),
    ));
  } catch (error) {
    core.setFailed(
      `Could not determine whether a merge freeze is active: ${error.message}`,
    );
    return;
  }

  if (!issue) {
    core.info("No merge freeze active.");
    return;
  }

  if (duplicates.length > 0) {
    core.warning(duplicatesMessage(issue, duplicates));
  }

  const mergeGroup = (context.payload || {}).merge_group;
  if (!mergeGroup) {
    core.info(
      `Merge freeze (#${issue.number}) is active, and it is enforced when a pull request enters the merge queue.`,
    );
    return;
  }

  const baseRef = String(mergeGroup.base_ref || "").replace(/^refs\/heads\//, "");
  if (baseRef !== FROZEN_BRANCH) {
    core.info(
      `Merge freeze (#${issue.number}) only covers \`${FROZEN_BRANCH}\`, not \`${baseRef}\`.`,
    );
    return;
  }

  const numbers = await pullRequestNumbersFromMergeGroup({
    github,
    context,
    core,
  });

  const pulls = [];
  for (const number of numbers) {
    try {
      const response = await withRetries({ core }, () =>
        github.rest.pulls.get({ owner, repo, pull_number: number }),
      );
      pulls.push(response.data);
    } catch (error) {
      // A number scraped from a commit subject need not be a pull request at
      // all. As long as the entry yields one, the freeze can still be judged.
      core.warning(`Could not read #${number}: ${error.message}`);
    }
  }

  if (pulls.length === 0) {
    core.setFailed(
      `Merge freeze (#${issue.number}) is active and the pull requests behind this merge queue entry could not be identified.`,
    );
    return;
  }

  const exempt = (pull) =>
    (pull.labels || []).some((label) => label.name === EXEMPT_LABEL);
  const blocked = pulls.filter((pull) => !exempt(pull));
  const list = (items) => items.map((pull) => `#${pull.number}`).join(", ");

  await core.summary
    .addHeading("Merge freeze", 3)
    .addRaw(
      blocked.length === 0
        ? `${list(pulls)} carries \`${EXEMPT_LABEL}\` and may merge during the freeze.`
        : `${list(blocked)} is blocked by the merge freeze.`,
    )
    .addBreak()
    .addLink(`Freeze issue #${issue.number}`, issue.html_url)
    .write();

  // Clear earlier "blocked" notices so an exempted pull request does not keep
  // claiming it cannot be merged.
  for (const pull of pulls.filter(exempt)) {
    await upsertComment({
      github,
      context,
      core,
      issueNumber: pull.number,
      marker: NOTICE_MARKER,
      body: `\`${EXEMPT_LABEL}\` is set, so merge freeze (#${issue.number}) no longer blocks this pull request.`,
      updateOnly: true,
    });
  }

  if (blocked.length === 0) {
    core.info(`${list(pulls)} is exempt from merge freeze (#${issue.number}).`);
    return;
  }

  const message = `Blocked by merge freeze (#${issue.number}). If this change is urgent enough to land during the freeze, add the \`${EXEMPT_LABEL}\` label.`;

  // The merge attempt is the first time the author hears about the freeze, so
  // spell out the way forward on the pull request itself.
  for (const pull of blocked) {
    await upsertComment({
      github,
      context,
      core,
      issueNumber: pull.number,
      marker: NOTICE_MARKER,
      body: `${message}\n\nSee ${issue.html_url} for the details of this freeze.`,
    });
  }

  // A batched entry is only as mergeable as its least mergeable member.
  core.setFailed(
    pulls.length === 1
      ? message
      : `${list(blocked)} of this merge group is blocked by merge freeze (#${issue.number}).`,
  );
}

// The gate runs before the rest of CI, so it cannot claim anything was merged.
// This runs once the merge has actually happened.
async function recordExemptMerge({ github, context, core }) {
  const pull = (context.payload || {}).pull_request;
  if (!pull || !pull.merged) return;

  if (String((pull.base || {}).ref || "") !== FROZEN_BRANCH) return;
  if (!(pull.labels || []).some((label) => label.name === EXEMPT_LABEL)) return;

  const { issue, duplicates } = await findFreezeIssue({ github, context });
  if (!issue) {
    core.info(
      `#${pull.number} was merged with \`${EXEMPT_LABEL}\`, but no freeze is active - nothing to record.`,
    );
    return;
  }

  await upsertComment({
    github,
    context,
    core,
    issueNumber: issue.number,
    marker: auditMarker(pull.number),
    body: `#${pull.number} (${pull.title}) was merged during the freeze, exempted by \`${EXEMPT_LABEL}\`.`,
  });
  core.info(`Recorded #${pull.number} on freeze issue #${issue.number}.`);

  await noteDuplicates({ github, context, core, issue, duplicates });
}

// Runs when an issue gets the freeze label, so a duplicate shows up on the
// freeze issue right away and not only at the next exempt merge.
async function reportDuplicateFreeze({ github, context, core }) {
  const { issue, duplicates } = await findFreezeIssue({ github, context });
  if (!issue) return;

  await noteDuplicates({ github, context, core, issue, duplicates });
}

// The gate can only read issues, so the duplicate warning goes on the freeze
// issue from the audit workflow. Once the duplicates are closed, an earlier
// warning is marked resolved instead of left behind.
async function noteDuplicates({ github, context, core, issue, duplicates }) {
  if (duplicates.length > 0) {
    core.warning(duplicatesMessage(issue, duplicates));
  }
  await upsertComment({
    github,
    context,
    core,
    issueNumber: issue.number,
    marker: DUPLICATE_MARKER,
    body:
      duplicates.length > 0
        ? duplicatesMessage(issue, duplicates)
        : `No other issue carries \`${FREEZE_LABEL}\` any more.`,
    updateOnly: duplicates.length === 0,
  });
}

module.exports = { gate, recordExemptMerge, reportDuplicateFreeze };
